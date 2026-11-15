// agv_fms fleet adapter: one per AGV (run in the robot's namespace, e.g. /agv3).
//
//  * BIDDING  : on /fms/bid_notice it predicts, with the fms_task planner, what the new task would cost this robot
//               (finish time of its whole queue, battery on the way, automatic recharging) and answers /fms/bid_proposal.
//  * QUEUE    : on /fms/task_assignment for this robot it re-plans its queue with the new task (the planner may add
//               charging stops) and keeps the order.
//  * EXECUTION: runs the queue step by step: GOTO tag (agv/goal_node -> agv_tag_nav), WAIT, CHARGE (until the battery
//               simulator / real battery reports the recharge level), and on a robot with a jack (parameter `jack`)
//               LIFT at the pickup tag / LOWER at the dropoff tag of a delivery (jack/cmd, checked on joint_states).
//  * STATE    : /fms/robot_state (4 Hz) and /fms/task_state on every change.
// In : agv/status (agv_tag_nav JSON), battery_state (sensor_msgs/BatteryState), /fms/bid_notice, /fms/task_assignment,
//      joint_states (sensor_msgs/JointState: lift_joint = jack height, only with a jack)
// Out: agv/goal_node, /fms/bid_proposal, /fms/robot_state, /fms/task_state, jack/cmd (std_msgs/Float64: height in m)
//  * TRAFFIC  : with the traffic scheduler running (use_traffic), a GOTO is driven as a reservation: the adapter plans the
//               tag path, reserves it (/fms/traffic/reservation), sends its navigator only the tags the scheduler grants
//               (agv/route_cmd, extended while driving), reports every tag reached (/fms/traffic/checkpoint) and, at the
//               goal, keeps holding that one tag. Waiting too long (a parked robot, a gridlock) -> re-route around the
//               tags other robots stand on. Without a scheduler it falls back to a plain goal (agv/goal_node).
//  * FOLLOWING: the scheduler's core (Open-RMF blockade) lets a robot follow another one up to the tag that one stands on;
//               the adapter sends its navigator only up to the last granted tag >= follow_gap from any robot on its path
//               ahead, so robots keep a planned gap instead of being stopped by their lidar.
//  * FOOTPRINT: carrying a pallet (0.82 m) the robot reserves with traffic_radius_loaded instead of traffic_radius and
//               tells its safety stop (agv/carrying: wider corridor, own legs masked, slower turns); a carried pallet keeps
//               away from standing ones (no_go). Routes avoid tags other robots have reserved where a similar way exists
//               (congestion_cost per tag).
//  * OBSTACLES: stopped by its lidar for obstacle_reroute_after s (not by a fleet robot), the obstacle's map position
//               (pose + heading x agv/obstacle_distance) gives the tag or lane it is on: blocked for obstacle_block_time s,
//               shared on /fms/blocked with every adapter, and the robot re-plans from its last tag around it.
//               A carried pallet that slipped (agv/pallet_slip) is put down where the robot is and the task fails.
//               A robot stuck longer than stuck_release_after keeps only the lane it is on, so others get past.
#include <algorithm>
#include <deque>
#include <set>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <fms_msgs/msg/bid_notice.hpp>
#include <fms_msgs/msg/bid_proposal.hpp>
#include <fms_msgs/msg/robot_state.hpp>
#include <fms_msgs/msg/task.hpp>
#include <fms_msgs/msg/task_assignment.hpp>
#include <fms_msgs/msg/jack_event.hpp>
#include <fms_msgs/msg/pallet_states.hpp>
#include <fms_msgs/msg/task_state.hpp>
#include <fms_msgs/msg/traffic_assignment.hpp>
#include <fms_msgs/msg/traffic_checkpoint.hpp>
#include <fms_msgs/msg/traffic_reservation.hpp>

#include <fms_task/BinaryPriorityScheme.hpp>
#include <fms_task/State.hpp>
#include <fms_task/TaskPlanner.hpp>
#include <fms_task/requests/ChargeBattery.hpp>
#include <fms_task/requests/ChargeBatteryFactory.hpp>
#include <fms_task/requests/Delivery.hpp>
#include <fms_task/requests/Loop.hpp>

#include "fms_common/robot_model.hpp"
#include "fms_common/tag_graph.hpp"

using fms_msgs::msg::Task;
using fms_msgs::msg::TaskState;
using fms_msgs::msg::TrafficCheckpoint;
namespace req = fms_task::requests;

namespace
{
struct Step
{
  enum Kind {GOTO, WAIT, CHARGE, LIFT, LOWER} kind;
  int tag = -1;          // GOTO
  double seconds = 0.0;  // WAIT
  bool jack() const {return kind == LIFT || kind == LOWER;}
};

struct Job
{
  Task task;                          // what the dispatcher sent (for automatic charging: synthesised)
  fms_task::ConstRequestPtr request;  // the planner's view of it
  bool automatic = false;             // added by the planner (charging), may be re-planned or interrupted
  // prediction made when the task was (re)planned into the queue - compared with what really happened
  double assigned_t = 0.0, pred_finish_t = 0.0, pred_soc = 0.0;   // [s sim time], [0..1]
};

double secs(fms_traffic::Duration d) {return std::chrono::duration<double>(d).count();}
}  // namespace

class FleetAdapter : public rclcpp::Node
{
public:
  FleetAdapter()
  : Node("fleet_adapter")
  {
    name_ = declare_parameter<std::string>("robot", get_namespace() + 1);   // "/agv3" -> "agv3"
    const auto map_file = declare_parameter<std::string>("tag_map_file", "");
    p_ = fms_common::declare_robot_params(*this);
    greedy_ = declare_parameter<bool>("greedy_planner", false);
    finish_with_charge_ = declare_parameter<bool>("return_to_charger_when_idle", true);
    arrive_tol_ = declare_parameter<double>("arrive_tolerance", 0.10);
    jack_ = declare_parameter<bool>("jack", false);                    // the robot has a lift plate (agv_fleet fleet.yaml)
    jack_height_ = declare_parameter<double>("jack_height", 0.06);     // [m] lift height while carrying
    jack_time_ = declare_parameter<double>("jack_time", 3.0);          // [s] one lift or lower, for the prediction
    jack_timeout_ = declare_parameter<double>("jack_timeout", 15.0);   // [s] not there by then: the task fails
    jack_tol_ = declare_parameter<double>("jack_tolerance", 0.002);    // [m]
    use_traffic_ = declare_parameter<bool>("use_traffic", true);        // drive by reservations when the scheduler runs
    traffic_radius_ = declare_parameter<double>("traffic_radius", 0.45);  // [m] footprint circle for path conflicts
    reroute_after_ = declare_parameter<double>("reroute_after", 12.0);  // [s] waiting for the same tag this long -> re-route
    lookahead_ = declare_parameter<int>("traffic_lookahead", 4);        // ask for this many tags ahead (smooth driving)
    pallet_keep_out_ = declare_parameter<double>("pallet_keep_out", 1.3); // [m] carrying: stay this far from standing pallets
    traffic_radius_loaded_ = declare_parameter<double>("traffic_radius_loaded", 0.60);  // [m] with a pallet (0.82 m, sweeps 0.58)
    follow_gap_ = declare_parameter<double>("follow_gap", 1.6);          // [m] centre to centre behind a robot on my path
    congestion_cost_ = declare_parameter<double>("congestion_cost", 0.8);  // [m] per tag another robot has reserved
    obstacle_after_ = declare_parameter<double>("obstacle_reroute_after", 4.0);   // [s] stopped by an obstacle -> re-route
    obstacle_ttl_ = declare_parameter<double>("obstacle_block_time", 60.0);       // [s] a reported obstacle blocks this long
    stuck_release_after_ = declare_parameter<double>("stuck_release_after", 20.0); // [s] stuck: keep only my lane
    body_front_ = declare_parameter<double>("body_front", 0.30);         // [m] nose ahead of the robot centre

    g_ = fms_common::load_tag_graph(map_file);
    if (!g_.robot_dock.count(name_)) {
      throw std::runtime_error("tag map has no dock (charger) tag for robot " + name_);
    }
    charger_tag_ = declare_parameter<int>("charger_tag", g_.robot_dock.at(name_));
    planner_ = make_planner();

    goal_pub_ = create_publisher<std_msgs::msg::Int32>("agv/goal_node", 10);
    route_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("agv/route_cmd", 10);
    res_pub_ = create_publisher<fms_msgs::msg::TrafficReservation>("/fms/traffic/reservation", rclcpp::QoS(50).reliable());
    cp_pub_ = create_publisher<TrafficCheckpoint>("/fms/traffic/checkpoint", rclcpp::QoS(50).reliable());
    subs_.push_back(create_subscription<fms_msgs::msg::TrafficAssignment>("/fms/traffic/assignment", rclcpp::QoS(10).reliable(),
      [this](fms_msgs::msg::TrafficAssignment::ConstSharedPtr m) {on_traffic(*m);}));
    subs_.push_back(create_subscription<fms_msgs::msg::RobotState>("/fms/robot_state", 20,
      [this](fms_msgs::msg::RobotState::ConstSharedPtr m) {
        if (m->name != name_) {others_[m->name] = Other{m->x, m->y, m->tag, now().seconds(), m->mode};}
      }));
    // other robots' reserved paths: tags on them cost congestion_cost (routes spread over parallel aisles)
    subs_.push_back(create_subscription<fms_msgs::msg::TrafficReservation>("/fms/traffic/reservation", rclcpp::QoS(50).reliable(),
      [this](fms_msgs::msg::TrafficReservation::ConstSharedPtr m) {
        if (m->robot == name_) {return;}
        if (m->tags.size() > 1) {others_paths_[m->robot] = m->tags;} else {others_paths_.erase(m->robot);}
      }));
    // obstacles reported by any adapter: {"robot": r, "tags": [t]} (a tag) or [a, b] (a lane), "ttl": s
    blocked_pub_ = create_publisher<std_msgs::msg::String>("/fms/blocked", rclcpp::QoS(20).reliable());
    subs_.push_back(create_subscription<std_msgs::msg::String>("/fms/blocked", rclcpp::QoS(20).reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          const auto j = nlohmann::json::parse(m->data);
          const auto tags = j.at("tags").get<std::vector<int>>();
          const double until = now().seconds() + j.value("ttl", obstacle_ttl_);
          if (tags.size() == 1) {blocked_tags_[tags[0]] = until;}
          if (tags.size() == 2) {blocked_lanes_[{std::min(tags[0], tags[1]), std::max(tags[0], tags[1])}] = until;}
        } catch (const std::exception &) {}
      }));
    carrying_pub_ = create_publisher<std_msgs::msg::Bool>("agv/carrying", 10);
    subs_.push_back(create_subscription<std_msgs::msg::Bool>("agv/pallet_slip", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {if (m->data) {slip_t_ = now().seconds();}}));
    subs_.push_back(create_subscription<std_msgs::msg::Float64>("agv/obstacle_distance", 10,
      [this](std_msgs::msg::Float64::ConstSharedPtr m) {
        obs_d_ = m->data; obs_t_ = now().seconds();
        if (m->data >= 0.0) {obs_seen_t_ = obs_t_; obs_d_last_ = m->data;}   // the safety stop held the robot for it
      }));
    bid_pub_ = create_publisher<fms_msgs::msg::BidProposal>("/fms/bid_proposal", 10);
    state_pub_ = create_publisher<fms_msgs::msg::RobotState>("/fms/robot_state", 10);
    task_pub_ = create_publisher<TaskState>("/fms/task_state", rclcpp::QoS(50).reliable());
    jack_event_pub_ = create_publisher<fms_msgs::msg::JackEvent>("/fms/jack_event", rclcpp::QoS(20).reliable());
    under_pallet_pub_ = create_publisher<std_msgs::msg::Bool>("agv/under_pallet", 10);
    // pallet leg tags seen by this robot's front camera (the pallet's identity, checked by the registry at pick-up)
    subs_.push_back(create_subscription<std_msgs::msg::String>("agv/tag_detections", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          const auto j = nlohmann::json::parse(m->data);
          if (j.value("cam", "") != "front") {return;}
          for (const auto & t : j["tags"]) {
            const int id = t.value("id", -1);
            if (id >= pallet_tag_min_id_ && id <= pallet_tag_max_id_) {leg_seen_[id] = now();}   // 501+: zone floor tags
          }
        } catch (const std::exception &) {}
      }));
    // tags with a pallet standing on them: a robot carrying a pallet must not drive through them
    subs_.push_back(create_subscription<fms_msgs::msg::PalletStates>("/fms/pallets",
      rclcpp::QoS(1).reliable().transient_local(), [this](fms_msgs::msg::PalletStates::ConstSharedPtr m) {
        pallet_tags_.clear();
        for (const auto & p : m->pallets) {if (p.tag >= 0) {pallet_tags_.insert(p.tag);}}
      }));
    if (jack_) {
      jack_pub_ = create_publisher<std_msgs::msg::Float64>("jack/cmd", 10);
      subs_.push_back(create_subscription<sensor_msgs::msg::JointState>("joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_joints(*m);}));
    }

    subs_.push_back(create_subscription<std_msgs::msg::String>("agv/status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {on_status(*m);}));
    subs_.push_back(create_subscription<sensor_msgs::msg::BatteryState>("battery_state", 10,
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr m) {soc_ = m->percentage; have_soc_ = true;}));
    subs_.push_back(create_subscription<fms_msgs::msg::BidNotice>("/fms/bid_notice", rclcpp::QoS(10).reliable(),
      [this](fms_msgs::msg::BidNotice::ConstSharedPtr m) {on_bid_notice(*m);}));
    subs_.push_back(create_subscription<fms_msgs::msg::TaskAssignment>("/fms/task_assignment", rclcpp::QoS(10).reliable(),
      [this](fms_msgs::msg::TaskAssignment::ConstSharedPtr m) {on_assignment(*m);}));

    timers_.push_back(create_wall_timer(std::chrono::milliseconds(200), [this] {execute();}));
    timers_.push_back(create_wall_timer(std::chrono::milliseconds(250), [this] {publish_state();}));   // others keep their gap by it
    RCLCPP_INFO(get_logger(), "%s: %zu tags, %zu lanes (both directions), charger tag %d, battery %.2f Ah @ %.0f V, %s",
      name_.c_str(), g_.graph.num_waypoints(), g_.graph.num_lanes(), charger_tag_, p_.capacity_ah, p_.voltage,
      jack_ ? "jack" : "no jack");
  }

private:
  // ------------------------------------------------------------------ planner
  std::unique_ptr<fms_task::TaskPlanner> make_planner()
  {
    auto params = fms_common::make_task_parameters(fms_common::make_planner(g_, p_), p_);
    fms_task::ConstRequestFactoryPtr finishing;
    if (finish_with_charge_) {
      finishing = std::make_shared<req::ChargeBatteryFactory>();   // after the last task: back to the charger
    }
    return std::make_unique<fms_task::TaskPlanner>(
      "planner_" + name_,
      fms_task::TaskPlanner::Configuration(params, fms_common::make_constraints(p_),
        fms_task::BinaryPriorityScheme::make_cost_calculator()),
      fms_task::TaskPlanner::Options(greedy_, nullptr, finishing));
  }

  // add_jack_time: a delivery of a robot with a jack takes one lift / lower longer at each end. The planner knows only
  // "wait at pickup / dropoff", so the jack time is added to these waits (steps_for() takes it out again).
  fms_task::ConstRequestPtr make_request(const Task & t, std::string & why, bool add_jack_time = true) const
  {
    const auto start = t.earliest_start.sec == 0 && t.earliest_start.nanosec == 0 ?
      fms_common::to_fms(now()) : fms_common::to_fms(rclcpp::Time(t.earliest_start, RCL_ROS_TIME));
    const auto prio = t.priority > 0 ? fms_task::BinaryPriorityScheme::make_high_priority() : nullptr;
    const auto wait = std::chrono::duration_cast<fms_traffic::Duration>(
      std::chrono::duration<double>(t.wait_s + (jack_ && add_jack_time ? jack_time_ : 0.0)));
    for (int tag : t.tags) {
      if (!g_.has_tag(tag)) {why = "unknown tag " + std::to_string(tag); return nullptr;}
    }
    switch (t.type) {
      case Task::DELIVERY:
        if (t.tags.size() != 2) {why = "delivery needs tags [pickup, dropoff]"; return nullptr;}
        return req::Delivery::make(g_.wp(t.tags[0]), wait, g_.wp(t.tags[1]), wait, fms_task::Payload({}), t.id, start, prio);
      case Task::PATROL:
        if (t.tags.size() != 2 || t.loops == 0) {why = "patrol needs tags [a, b] and loops >= 1"; return nullptr;}
        return req::Loop::make(g_.wp(t.tags[0]), g_.wp(t.tags[1]), t.loops, t.id, start, prio);
      case Task::GOTO:   // a one-way trip = a loop whose start and finish are the goal
        if (t.tags.size() != 1) {why = "goto needs tags [goal]"; return nullptr;}
        return req::Loop::make(g_.wp(t.tags[0]), g_.wp(t.tags[0]), 1, t.id, start, prio);
      case Task::CHARGE:
        return req::ChargeBattery::make(start, prio, false);
    }
    why = "unknown task type";
    return nullptr;
  }

  // the robot's state now (or at the end of the task it is doing, if that one cannot be interrupted)
  fms_task::State planning_start(int & start_tag) const
  {
    start_tag = tag_now_;
    fms_task::State s;
    s.load_basic(fms_traffic::agv::Plan::Start(fms_common::to_fms(now()), g_.wp(tag_now_), yaw_),
      g_.wp(charger_tag_), soc_);
    if (!active_ || active_->job.automatic) {
      return s;
    }
    // finish the current task first: predict its remaining part from here
    std::string why;
    const auto rest = remaining_request(why);
    if (!rest) {
      return s;
    }
    const auto r = planner_->plan(fms_common::to_fms(now()), {s}, {rest});
    if (const auto * a = std::get_if<fms_task::TaskPlanner::Assignments>(&r)) {
      for (const auto & as : a->at(0)) {
        if (as.request()->booking()->id() == rest->booking()->id()) {
          start_tag = g_.tag(as.finish_state().waypoint().value());
          return as.finish_state();
        }
      }
    }
    return s;
  }

  // the not-yet-done steps of the active task as a request (for prediction only)
  fms_task::ConstRequestPtr remaining_request(std::string & why) const
  {
    std::vector<int> gotos;
    double wait = 0.0;
    for (std::size_t k = active_->k; k < active_->steps.size(); ++k) {
      const auto & st = active_->steps[k];
      if (st.kind == Step::GOTO) {gotos.push_back(st.tag);} else if (st.kind == Step::WAIT) {wait += st.seconds;}
      else if (st.jack()) {wait += jack_time_;}
    }
    Task t = active_->job.task;
    t.id = t.id + "#rest";
    t.earliest_start = builtin_interfaces::msg::Time();
    if (gotos.empty()) {
      t.type = Task::GOTO; t.tags = {tag_now_};
    } else {
      t.type = Task::DELIVERY; t.tags = {gotos.front(), gotos.back()}; t.wait_s = wait / 2.0;
    }
    return make_request(t, why, false);   // the jack steps still to do are already in `wait`
  }

  std::vector<fms_task::ConstRequestPtr> pending_requests() const
  {
    std::vector<fms_task::ConstRequestPtr> v;
    for (const auto & j : queue_) {
      if (!j.automatic) {v.push_back(j.request);}   // automatic charging is re-decided by the planner
    }
    return v;
  }

  // ------------------------------------------------------------------ bidding
  void on_bid_notice(const fms_msgs::msg::BidNotice & n)
  {
    const Task & t = n.task;
    if (!t.robot.empty() && t.robot != name_) {
      return;
    }
    fms_msgs::msg::BidProposal b;
    b.task_id = t.id;
    b.robot = name_;
    b.start_soc = soc_;
    b.queue_length = queue_.size() + (active_ ? 1 : 0);
    std::string why;
    if (!have_pose_ || !have_soc_) {
      why = "robot state unknown (no agv/status or battery_state yet)";
    }
    fms_task::ConstRequestPtr r = why.empty() ? make_request(t, why) : nullptr;
    if (r) {
      int start_tag = -1;
      const auto s = planning_start(start_tag);
      b.start_tag = start_tag;
      auto pending = pending_requests();
      double prev = 0.0;
      if (!pending.empty()) {
        const auto rp = planner_->plan(fms_common::to_fms(now()), {s}, pending);
        if (const auto * a = std::get_if<fms_task::TaskPlanner::Assignments>(&rp)) {prev = planner_->compute_cost(*a);}
      }
      pending.push_back(r);
      const auto rn = planner_->plan(fms_common::to_fms(now()), {s}, pending);
      if (const auto * a = std::get_if<fms_task::TaskPlanner::Assignments>(&rn)) {
        for (const auto & as : a->at(0)) {
          if (as.request()->booking()->id() == t.id) {
            b.feasible = true;
            b.prev_cost = prev;
            b.new_cost = planner_->compute_cost(*a);
            b.finish_time = fms_common::to_ros(as.finish_state().time().value());
            b.finish_soc = as.finish_state().battery_soc().value();
          }
        }
        if (!b.feasible) {why = "planner did not place the task";}
      } else {
        const auto e = std::get<fms_task::TaskPlanner::TaskPlannerError>(rn);
        why = e == fms_task::TaskPlanner::TaskPlannerError::low_battery ? "battery too low even after charging" :
          e == fms_task::TaskPlanner::TaskPlannerError::limited_capacity ? "battery capacity too small for this task" :
          "planner error";
      }
    }
    b.reason = why;
    bid_pub_->publish(b);
    if (b.feasible) {
      RCLCPP_INFO(get_logger(), "bid %s: from tag %d, battery %.0f%% -> %.0f%%, queue %u, cost %.1f -> %.1f s",
        t.id.c_str(), b.start_tag, 100 * b.start_soc, 100 * b.finish_soc, b.queue_length, b.prev_cost, b.new_cost);
    } else {
      RCLCPP_WARN(get_logger(), "no bid for %s: %s", t.id.c_str(), why.c_str());
    }
  }

  // ------------------------------------------------------------------ assignment -> queue
  void on_assignment(const fms_msgs::msg::TaskAssignment & m)
  {
    if (m.robot != name_) {
      return;
    }
    std::string why;
    auto r = make_request(m.task, why);
    if (!r) {
      return report(m.task.id, TaskState::FAILED, why);
    }
    if (active_ && active_->job.automatic) {          // charging / returning home is interrupted by real work
      RCLCPP_INFO(get_logger(), "interrupting %s for %s", active_->job.task.id.c_str(), m.task.id.c_str());
      report(active_->job.task.id, TaskState::CANCELLED, "interrupted by " + m.task.id);
      active_.reset();
    }
    int start_tag = -1;
    const auto s = planning_start(start_tag);
    auto pending = pending_requests();
    pending.push_back(r);
    std::map<std::string, Task> tasks;
    for (const auto & j : queue_) {tasks[j.task.id] = j.task;}
    tasks[m.task.id] = m.task;

    const auto res = planner_->plan(fms_common::to_fms(now()), {s}, pending);
    const auto * a = std::get_if<fms_task::TaskPlanner::Assignments>(&res);
    if (!a) {
      return report(m.task.id, TaskState::FAILED, "re-planning failed");
    }
    std::deque<Job> q;
    std::ostringstream order;
    for (const auto & as : a->at(0)) {
      Job j;
      j.request = as.request();
      const auto & id = j.request->booking()->id();
      if (tasks.count(id)) {
        j.task = tasks[id];
      } else {                                         // added by the planner: a charging stop
        j.automatic = true;
        j.task.id = id;
        j.task.type = Task::CHARGE;
      }
      j.assigned_t = now().seconds();
      j.pred_finish_t = fms_common::to_ros(as.finish_state().time().value()).seconds();
      j.pred_soc = as.finish_state().battery_soc().value();
      order << id << (j.automatic ? "(auto)" : "") << " ";
      q.push_back(j);
    }
    queue_ = q;
    report(m.task.id, TaskState::ASSIGNED, "queue: " + order.str());
    RCLCPP_INFO(get_logger(), "assigned %s; queue: %s", m.task.id.c_str(), order.str().c_str());
  }

  // ------------------------------------------------------------------ execution
  struct Active
  {
    Job job;
    std::vector<Step> steps;
    std::size_t k = 0;
    bool goal_sent = false;
    rclcpp::Time step_start;
    std::string abort{};       // set: the remaining steps were replaced (e.g. put a slipped pallet down) and the task fails
  };

  std::vector<Step> steps_for(const Job & j) const
  {
    std::vector<Step> s;
    const auto & d = j.request->description();
    if (auto del = std::dynamic_pointer_cast<const req::Delivery::Description>(d)) {
      const double jack_s = jack_ ? jack_time_ : 0.0;   // part of the planner's waits, see make_request()
      s.push_back({Step::GOTO, g_.tag(del->pickup_waypoint())});
      if (jack_) {s.push_back({Step::LIFT});}
      s.push_back({Step::WAIT, -1, secs(del->pickup_wait()) - jack_s});
      s.push_back({Step::GOTO, g_.tag(del->dropoff_waypoint())});
      if (jack_) {s.push_back({Step::LOWER});}
      s.push_back({Step::WAIT, -1, secs(del->dropoff_wait()) - jack_s});
    } else if (auto loop = std::dynamic_pointer_cast<const req::Loop::Description>(d)) {
      const int a = g_.tag(loop->start_waypoint()), b = g_.tag(loop->finish_waypoint());
      s.push_back({Step::GOTO, a});
      for (std::size_t k = 0; a != b && k + 1 < 2 * loop->num_loops(); ++k) {   // a->b->a ... ends at b
        s.push_back({Step::GOTO, k % 2 == 0 ? b : a});
      }
    } else {                                           // ChargeBattery
      s.push_back({Step::GOTO, charger_tag_});
      s.push_back({Step::CHARGE});
    }
    return s;
  }

  void execute()
  {
    if (!have_pose_) {
      return;
    }
    // standing centred under a pallet (e.g. right after putting it down): the safety stop then ignores the ring of its
    // legs, so the robot can turn on the spot and drive out
    if (tag_now_ >= 0) {
      const auto & c = g_.xy[g_.wp(tag_now_)];
      std_msgs::msg::Bool u;
      u.data = pallet_tags_.count(tag_now_) && std::hypot(c.x() - x_, c.y() - y_) < 0.10;
      under_pallet_pub_->publish(u);
    }
    std_msgs::msg::Bool cm;                            // the safety stop's footprint: robot or robot + pallet
    cm.data = jack_ && carrying_;
    carrying_pub_->publish(cm);
    if (!active_) {
      if (traffic_on() && tag_now_ >= 0 && (tr_.path.empty() || tr_.path.size() == 1)) {
        hold(tag_now_);                               // parked: others must not drive over this tag
      }
      if (queue_.empty()) {
        return;
      }
      const auto & j = queue_.front();
      if (fms_common::to_fms(now()) < j.request->booking()->earliest_start_time()) {
        return;
      }
      active_ = Active{j, steps_for(j), 0, false, now()};
      queue_.pop_front();                              // j refers to the popped element: use active_ from here
      report(active_->job.task.id, TaskState::ACTIVE, "started");
    }
    auto & a = *active_;
    if (a.k >= a.steps.size() && !a.abort.empty()) {
      report(a.job.task.id, TaskState::FAILED, a.abort);
      RCLCPP_ERROR(get_logger(), "task %s failed: %s", a.job.task.id.c_str(), a.abort.c_str());
      active_.reset();
      return;
    }
    if (a.k >= a.steps.size()) {
      char d[200];
      const double t = now().seconds();
      std::snprintf(d, sizeof(d), "took %.1f s (predicted %.1f s), battery %.1f%% (predicted %.1f%%)",
        t - a.job.assigned_t, a.job.pred_finish_t - a.job.assigned_t, 100 * soc_, 100 * a.job.pred_soc);
      report(a.job.task.id, TaskState::COMPLETED, d);
      RCLCPP_INFO(get_logger(), "task %s completed: %s", a.job.task.id.c_str(), d);
      active_.reset();
      return;
    }
    const auto & st = a.steps[a.k];
    bool done = false;
    switch (st.kind) {
      case Step::GOTO:
        if (traffic_on()) {
          if (!goto_traffic(a, st.tag, done)) {
            return;                                    // no path: the task has been failed
          }
          break;
        }
        if (!a.goal_sent) {
          std_msgs::msg::Int32 g;
          g.data = st.tag;
          goal_pub_->publish(g);
          a.goal_sent = true;
          a.step_start = now();
          mode_ = "MOVING";
        } else {
          const auto & xy = g_.xy[g_.wp(st.tag)];
          done = nav_goal_ == st.tag && nav_state_ == "ARRIVED" && std::hypot(xy.x() - x_, xy.y() - y_) < arrive_tol_;
          mode_ = nav_state_ == "BLOCKED" ? "BLOCKED" : nav_state_ == "LOST" ? "LOST" : "MOVING";
          if (!done && nav_goal_ != st.tag && (now() - a.step_start).seconds() > 3.0) {
            a.goal_sent = false;                       // the navigator did not take the goal: send it again
          }
        }
        break;
      case Step::WAIT:
        mode_ = "WAITING";
        done = (now() - a.step_start).seconds() >= st.seconds;
        break;
      case Step::CHARGE:
        mode_ = "CHARGING";
        done = soc_ >= p_.recharge_soc - 0.005;
        break;
      case Step::LIFT:
      case Step::LOWER:
        mode_ = st.kind == Step::LIFT ? "LIFTING" : "LOWERING";
        if (!move_jack(st.kind == Step::LIFT ? jack_height_ : 0.0, a.step_start, done)) {
          return;                                      // timed out: the task has been failed
        }
        break;
    }
    if (done) {
      if (st.jack()) {                                  // tell the pallet registry: picked up / put down here
        fms_msgs::msg::JackEvent e;
        e.stamp = now();
        e.robot = name_;
        e.task_id = a.job.task.id;
        e.tag = tag_now_;
        e.event = st.kind == Step::LIFT ? fms_msgs::msg::JackEvent::LIFTED : fms_msgs::msg::JackEvent::LOWERED;
        for (const auto & [id, t] : leg_seen_) {
          if ((now() - t).seconds() < 20.0) {e.seen_tags.push_back(id);}
        }
        jack_event_pub_->publish(e);
        carrying_ = st.kind == Step::LIFT;
      }
      ++a.k;
      a.goal_sent = false;
      a.step_start = now();
    }
  }

  // tags to keep out of a route: every tag with a pallet standing on it, except the goal. A carried pallet would hit it;
  // an empty robot could drive under it, but then it would reach its own pallet from the side, not through the open
  // front with the leg tags (the pallet's identity check needs to see them)
  std::set<int> no_go(int target) const
  {
    std::set<int> s;
    for (int t : pallet_tags_) {if (t != target) {s.insert(t);}}
    if (carrying_) {               // a carried pallet (0.82 m) must not brush past a standing one: keep 1.3 m from them
      for (std::size_t w = 0; w < g_.xy.size(); ++w) {
        const int t = g_.tag(w);
        for (int p : pallet_tags_) {
          if (t != target && p != target && (g_.xy[w] - g_.xy[g_.wp(p)]).norm() < pallet_keep_out_) {s.insert(t);}
        }
      }
    }
    return s;
  }

  // ------------------------------------------------------------------ traffic (reservations at the traffic scheduler)
  bool traffic_on() {return use_traffic_ && count_publishers("/fms/traffic/assignment") > 0;}

  // Reserve `path` (tag ids, path[0] = where the robot is). A new reservation replaces the old one.
  void reserve(const std::vector<int> & path, bool want_to_go)
  {
    const int reroutes = tr_.reroutes;
    tr_ = Traffic{};
    tr_.rid = ++rid_;
    tr_.path = path;
    tr_.since = now();
    tr_.reroutes = reroutes;
    fms_msgs::msg::TrafficReservation m;
    m.robot = name_;
    m.reservation_id = tr_.rid;
    m.tags = path;
    tr_.radius = jack_ && carrying_ ? traffic_radius_loaded_ : traffic_radius_;
    m.radius = tr_.radius;
    res_pub_->publish(m);
    checkpoint(0, TrafficCheckpoint::REACHED);
    if (want_to_go) {
      ask_ahead();
    }
  }

  // "ready" up to `lookahead_` tags ahead: the moderator grants as far as that is free of conflicts (ready(k) asks
  // for the path up to tag k+1), so the robot drives on without stopping at every tag
  void ask_ahead()
  {
    if (tr_.path.size() < 2) {
      return;
    }
    const std::size_t k = std::min(tr_.reached + static_cast<std::size_t>(lookahead_) - 1, tr_.path.size() - 2);
    if (!tr_.asked || k > tr_.ready) {
      tr_.ready = k;
      tr_.asked = true;
      checkpoint(k, TrafficCheckpoint::READY);
    }
  }

  void checkpoint(std::size_t k, uint8_t event)
  {
    TrafficCheckpoint c;
    c.robot = name_;
    c.reservation_id = tr_.rid;
    c.checkpoint = k;
    c.event = event;
    cp_pub_->publish(c);
  }

  // stand on one tag: nobody else may drive over it
  void hold(int tag)
  {
    const double r = jack_ && carrying_ ? traffic_radius_loaded_ : traffic_radius_;
    if (tr_.path.size() != 1 || tr_.path[0] != tag || tr_.radius != r) {
      reserve({tag}, false);
    }
  }

  // ------------------------------------------------------------------ planning (graph + what is in the way)
  // shortest path from -> target: never through `avoid`, around tags / lanes reported blocked (obstacles), and with a
  // cost on tags other robots have reserved (spread over parallel aisles). A path through reported obstacles is still
  // taken when there is no other (the obstacle may be gone; the robot then stops and reports again)
  std::vector<int> plan(int from, int target, std::set<int> avoid)
  {
    const double t = now().seconds();
    std::set<int> av = avoid;
    for (const auto & [tag, until] : blocked_tags_) {if (until > t && tag != target && tag != from) {av.insert(tag);}}
    std::set<std::pair<int, int>> lanes;
    for (const auto & [e, until] : blocked_lanes_) {if (until > t) {lanes.insert(e);}}
    std::map<int, double> extra;
    for (const auto & [r, p] : others_paths_) {for (int tag : p) {extra[tag] += congestion_cost_;}}
    auto path = g_.shortest_path(from, target, av, lanes, extra);
    if (path.empty()) {
      path = g_.shortest_path(from, target, avoid, {}, extra);
    }
    return path;
  }

  // does the rest of my reserved path (after the tag reached) use a tag / lane reported blocked since it was planned?
  bool path_blocked() const
  {
    const double t = now().seconds();
    for (std::size_t i = tr_.reached + 1; i < tr_.path.size(); ++i) {
      const int a = tr_.path[i - 1], b = tr_.path[i];
      auto bt = blocked_tags_.find(b);
      if (bt != blocked_tags_.end() && bt->second > t && i + 1 < tr_.path.size()) {return true;}
      auto bl = blocked_lanes_.find({std::min(a, b), std::max(a, b)});
      if (bl != blocked_lanes_.end() && bl->second > t) {return true;}
    }
    return false;
  }

  static double seg_dist(const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
  {
    const Eigen::Vector2d ab = b - a;
    const double l2 = ab.squaredNorm();
    const double t = l2 < 1e-12 ? 0.0 : std::clamp((p - a).dot(ab) / l2, 0.0, 1.0);
    return (p - (a + t * ab)).norm();
  }

  static std::size_t index_of(const std::string & n)
  {
    std::size_t k = 0;
    for (char c : n) {if (std::isdigit(static_cast<unsigned char>(c))) {k = k * 10 + (c - '0');}}
    return k;
  }

  // the furthest granted path index this robot may drive to now: the last tag >= follow_gap from every robot that is on
  // its path ahead (within 0.5 m of the lanes from here to the granted end). A DRIVING robot near one of my next tags but
  // not on my lanes (turning off, crossing) counts only if its number is lower (it goes first) - two robots never wait for
  // each other - and only up to the tag before it. Robots standing off my lanes (parked at a dock next to the spine,
  // charging) never count: the scheduler keeps tags that robots stand on. Head-on traffic is the scheduler's job.
  std::size_t gap_limit() const
  {
    std::size_t end = tr_.granted;
    if (tr_.path.size() < 2) {return end;}
    const double t = now().seconds();
    for (const auto & [n, o] : others_) {
      if (t - o.t > 2.0) {continue;}
      const Eigen::Vector2d p(o.x, o.y);
      std::size_t hit = 0;
      Eigen::Vector2d a(x_, y_);
      for (std::size_t i = tr_.reached + 1; i <= tr_.granted && i < tr_.path.size(); ++i) {
        const Eigen::Vector2d b = g_.xy[g_.wp(tr_.path[i])];
        if (seg_dist(p, a, b) < 0.5) {hit = i; break;}
        a = b;
      }
      if (hit) {                                       // on my lanes: stay follow_gap behind it
        std::size_t j = hit - 1;
        while (j > tr_.reached && (g_.xy[g_.wp(tr_.path[j])] - p).norm() < follow_gap_) {--j;}
        end = std::min(end, j);
        continue;
      }
      if (o.mode != "MOVING" || index_of(n) >= robot_index()) {continue;}
      for (std::size_t i = tr_.reached + 1; i <= tr_.granted && i < tr_.path.size(); ++i) {
        if ((g_.xy[g_.wp(tr_.path[i])] - p).norm() < 0.9) {end = std::min(end, i - 1); break;}
      }
    }
    return end;
  }

  // send the navigator the route up to what is granted and keeps the gap (extend, or shorten while driving)
  void send_route()
  {
    if (tr_.stand || tr_.path.size() < 2) {
      return;
    }
    const std::size_t end = std::min(tr_.granted, gap_limit());
    tr_.limit = end;
    std::size_t e = tr_.sent;
    if (end > tr_.sent && end > tr_.reached) {
      e = end;
    } else if (end < tr_.sent) {
      e = std::max(end, tr_.reached + 1);              // the tag it is driving to stays in the route
    }
    if (e == tr_.sent || e <= tr_.reached || e >= tr_.path.size()) {
      return;
    }
    std_msgs::msg::Int32MultiArray cmd;
    cmd.data.assign(tr_.path.begin() + tr_.reached, tr_.path.begin() + e + 1);
    route_pub_->publish(cmd);
    if (e < tr_.sent) {
      RCLCPP_INFO(get_logger(), "keeping %.1f m behind the robot ahead: route shortened to tag %d", follow_gap_, tr_.path[e]);
    }
    tr_.sent = e;
    tr_.since = now();
  }

  // keep only the lane the robot is on (stuck, slipped pallet): the scheduler frees the rest for the others; no driving
  void stand_here()
  {
    std::vector<int> keep{tag_now_};
    if (tr_.path.size() >= 2 && tr_.reached + 1 < tr_.path.size()) {keep = {tr_.path[tr_.reached], tr_.path[tr_.reached + 1]};}
    reserve(keep, keep.size() > 1);
    tr_.stand = true;
  }

  // the obstacle the lidar stopped for, on the map: -> {tag} or {a, b} (lane) of the WHOLE graph (not only my path: after a
  // re-route the same obstacle must keep the same tag / lane), or {} if it is a fleet robot or on my target
  std::vector<int> locate_obstacle(int target) const
  {
    const Eigen::Vector2d me(x_, y_), dir(std::cos(yaw_), std::sin(yaw_));
    const Eigen::Vector2d p = me + (body_front_ + std::max(0.0, obs_d_last_)) * dir;
    const double t = now().seconds();
    for (const auto & [n, o] : others_) {
      if (t - o.t < 2.0 && (Eigen::Vector2d(o.x, o.y) - p).norm() < 0.9) {return {};}
    }
    int best_tag = -1;
    double best = 0.6;
    for (std::size_t w = 0; w < g_.xy.size(); ++w) {                     // on / near a tag (not the one I stand on)
      const double d = (g_.xy[w] - p).norm();
      if (d < best && (g_.xy[w] - me).norm() > 0.4) {best = d; best_tag = g_.tag(w);}
    }
    if (best_tag >= 0) {
      if (best_tag == target) {return {};}                                // on my target: nothing to drive around
      return {best_tag};
    }
    std::vector<int> lane;
    best = 0.5;
    for (std::size_t u = 0; u < g_.xy.size(); ++u) {                     // on a lane
      for (const auto li : g_.graph.lanes_from(u)) {
        const std::size_t v = g_.graph.get_lane(li).exit().waypoint_index();
        const double d = seg_dist(p, g_.xy[u], g_.xy[v]);
        if (d < best) {best = d; lane = {g_.tag(u), g_.tag(v)};}
      }
    }
    if (!lane.empty()) {return lane;}
    if (tr_.reached + 1 < tr_.path.size()) {return {tr_.path[tr_.reached], tr_.path[tr_.reached + 1]};}
    return {};
  }

  // a new path while the navigator may still be on the old one: cancel its route first, so it takes the new one as a new
  // route (a new path that contains the tag it was driving to would otherwise be taken as an extension of the old route)
  void reroute(const std::vector<int> & path)
  {
    std_msgs::msg::Int32 g;
    g.data = -1;
    goal_pub_->publish(g);
    reserve(path, true);
  }

  // one GOTO under traffic control; false = no path (task failed)
  bool goto_traffic(Active & a, int target, bool & done)
  {
    const double t = now().seconds();
    if (!a.goal_sent) {                                // plan and reserve the path
      tr_.reroutes = 0;
      auto path = plan(tag_now_, target, no_go(target));
      if (path.empty()) {
        fail_active("no path from tag " + std::to_string(tag_now_) + " to " + std::to_string(target) +
          (jack_ && carrying_ ? " for a robot carrying a pallet (standing pallets in the way)" : ""));
        return false;
      }
      reserve(path, true);
      a.goal_sent = true;
      a.step_start = now();
      mode_ = "MOVING";
      blocked_since_ = -1.0;
      RCLCPP_INFO(get_logger(), "%s: reserved path to %d (%zu tags%s)", a.job.task.id.c_str(), target, path.size(),
        jack_ && carrying_ ? ", carrying: loaded footprint" : "");
      return true;
    }
    // the pallet on the plate slipped (the safety stop sees its legs where they should not be): put it down right here
    if (jack_ && carrying_ && t - slip_t_ < 1.5) {
      std_msgs::msg::Int32 g;
      g.data = -1;
      goal_pub_->publish(g);
      stand_here();
      char d[200];
      std::snprintf(d, sizeof(d), "the carried pallet slipped on the lift plate near tag %d: put down there, task stopped", tag_now_);
      a.steps.erase(a.steps.begin() + static_cast<long>(a.k), a.steps.end());
      a.steps.push_back({Step::LOWER});
      a.abort = d;
      a.step_start = now();
      RCLCPP_ERROR(get_logger(), "%s", d);
      return true;
    }
    const auto & xy = g_.xy[g_.wp(target)];
    const bool there = std::hypot(xy.x() - x_, xy.y() - y_) < arrive_tol_;
    if (there && (tr_.path.size() == 1 || (nav_state_ == "ARRIVED" && nav_goal_ == target))) {
      done = true;
      hold(target);
      return true;
    }
    // reserved only a piece of the way (it was stuck and gave the rest back) and that piece is driven: plan the rest
    if (!tr_.stand && !stuck_released_ && (tr_.path.empty() || tr_.path.back() != target) && tr_.reached + 1 >= tr_.path.size()) {
      a.goal_sent = false;
      return true;
    }
    // the navigator forgot the route (restarted) or the robot is not where the reservation says: plan again from here
    const bool off_path = std::find(tr_.path.begin(), tr_.path.end(), tag_now_) == tr_.path.end();
    if ((nav_state_ == "IDLE" || off_path) && tr_.granted > tr_.reached && (now() - tr_.since).seconds() > 5.0) {
      RCLCPP_WARN(get_logger(), "navigator idle / robot off its reserved path at tag %d: planning again", tag_now_);
      a.goal_sent = false;
      return true;
    }
    // a pallet was put down on the way (or the robot picked one up), or an obstacle was reported on my path since it was
    // planned: plan around it now
    {
      const auto avoid = no_go(target);
      bool replan = path_blocked();
      for (std::size_t i = tr_.reached + 1; !replan && i + 1 < tr_.path.size(); ++i) {replan = avoid.count(tr_.path[i]) > 0;}
      if (replan && t - last_replan_t_ > 3.0) {
        last_replan_t_ = t;
        auto path = plan(tr_.path[tr_.reached], target, avoid);
        if (!path.empty() && path != std::vector<int>(tr_.path.begin() + tr_.reached, tr_.path.end())) {
          RCLCPP_WARN(get_logger(), "a pallet or a reported obstacle is now on my path: re-planning (%zu tags)", path.size());
          reroute(path);
          return true;
        }
      }
    }
    send_route();                                      // grants and the gap behind robots ahead change all the time
    // stopped by the lidar: where is the obstacle? Not a fleet robot -> block its tag / lane and drive around it
    // held by an obstacle: the navigator says BLOCKED, or the safety stop reported one in the last 1.5 s (while the robot
    // creeps up to it the state flips between BLOCKED and moving; that must not restart the clock)
    const bool obstructed = nav_state_ == "BLOCKED" || t - obs_seen_t_ < 1.5;
    if (obstructed) {
      if (blocked_since_ < 0) {blocked_since_ = t;}
      const double stuck = t - blocked_since_;
      if (stuck > obstacle_after_ && t - obs_seen_t_ < 1.5 && t - last_obstacle_t_ > obstacle_after_) {
        last_obstacle_t_ = t;
        const auto where = locate_obstacle(target);
        if (!where.empty()) {
          std_msgs::msg::String msg;
          msg.data = nlohmann::json({{"robot", name_}, {"tags", where}, {"ttl", obstacle_ttl_},
            {"x", x_ + (body_front_ + obs_d_last_) * std::cos(yaw_)}, {"y", y_ + (body_front_ + obs_d_last_) * std::sin(yaw_)}}).dump();
          blocked_pub_->publish(msg);
          const double until = t + obstacle_ttl_;
          if (where.size() == 1) {blocked_tags_[where[0]] = until;} else {blocked_lanes_[{std::min(where[0], where[1]), std::max(where[0], where[1])}] = until;}
          const int from = tr_.path[tr_.reached];
          auto path = plan(from, target, no_go(target));
          const bool same = path == std::vector<int>(tr_.path.begin() + tr_.reached, tr_.path.end());
          if (!path.empty() && !same) {
            RCLCPP_WARN(get_logger(), "obstacle %.2f m ahead on %s %s: blocked for %.0f s, re-routing from tag %d (%zu tags)",
              obs_d_last_, where.size() == 1 ? "tag" : "lane", where.size() == 1 ? std::to_string(where[0]).c_str() :
              (std::to_string(where[0]) + "-" + std::to_string(where[1])).c_str(), obstacle_ttl_, from, path.size());
            reroute(path);
            blocked_since_ = -1.0;
            return true;
          }
          RCLCPP_WARN(get_logger(), "obstacle %.2f m ahead: no other way to tag %d, waiting", obs_d_last_, target);
        }
      }
      if (stuck > stuck_release_after_ && !stuck_released_) {   // once per standstill
        RCLCPP_WARN(get_logger(), "stuck for %.0f s at tag %d: keeping only my lane, the others may pass", stuck, tag_now_);
        stand_here();
        tr_.stand = false;                             // still wants to go on: the route is sent again when it can
        stuck_released_ = true;
      }
    } else {
      blocked_since_ = -1.0;
      stuck_released_ = false;
    }
    const bool waiting = tr_.limit <= tr_.reached && tr_.reached + 1 < tr_.path.size();
    mode_ = waiting ? "WAIT_TRAFFIC" : nav_state_ == "BLOCKED" ? "BLOCKED" : nav_state_ == "LOST" ? "LOST" : "MOVING";
    // waiting for the same tag too long: re-route around the tags other robots stand on (and the one we wait for)
    if (waiting && (now() - tr_.since).seconds() > reroute_after_ + 3.0 * robot_index() && tr_.reroutes < 3) {
      std::set<int> avoid = no_go(target);
      avoid.insert(tr_.path[tr_.reached + 1]);
      for (const auto & [n, o] : others_) {if (o.tag >= 0) {avoid.insert(o.tag);}}
      auto path = plan(tr_.path[tr_.reached], target, avoid);
      tr_.reroutes++;
      tr_.since = now();
      if (!path.empty() && path != std::vector<int>(tr_.path.begin() + tr_.reached, tr_.path.end())) {
        RCLCPP_WARN(get_logger(), "waited %.0f s for tag %d: re-routing around it (%zu tags)", reroute_after_,
          tr_.path[tr_.reached + 1], path.size());
        const int r = tr_.reroutes;
        reroute(path);
        tr_.reroutes = r;
      }
    }
    return true;
  }

  std::size_t robot_index() const
  {
    std::size_t k = 0;
    for (char c : name_) {if (std::isdigit(static_cast<unsigned char>(c))) {k = k * 10 + (c - '0');}}
    return k;
  }

  // the scheduler's grants: drive on up to the granted tag
  void on_traffic(const fms_msgs::msg::TrafficAssignment & m)
  {
    if (tr_.path.empty()) {
      return;
    }
    bool listed = false;
    for (std::size_t i = 0; i < m.robots.size(); ++i) {
      if (m.robots[i] != name_) {continue;}
      listed = true;
      if (m.reservation_ids[i] != tr_.rid) {continue;}
      tr_.granted = std::min<std::size_t>(m.end[i], tr_.path.size() - 1);
      send_route();
    }
    if (!listed && (now() - last_reannounce_).seconds() > 3.0) {   // the scheduler was restarted: reserve again
      last_reannounce_ = now();
      std::vector<int> rest(tr_.path.begin() + tr_.reached, tr_.path.end());
      reserve(rest, rest.size() > 1);
    }
  }

  // progress along the reserved path, from the navigator's status
  void traffic_progress(const nlohmann::json & j)
  {
    if (tr_.path.size() < 2) {
      return;
    }
    std::size_t k = tr_.reached;
    if (j.contains("next") && j["next"].is_number()) {               // driving towards path[i]: path[i-1] is done
      const int next = j["next"].get<int>();
      for (std::size_t i = tr_.reached + 1; i < tr_.path.size(); ++i) {
        if (tr_.path[i] == next) {k = std::max(k, i - 1); break;}
      }
    }
    const auto & xy = g_.xy[g_.wp(tr_.path[tr_.sent])];
    if (nav_state_ == "ARRIVED" && nav_goal_ == tr_.path[tr_.sent] && std::hypot(xy.x() - x_, xy.y() - y_) < arrive_tol_) {
      k = std::max(k, tr_.sent);                      // stopped at the end of what was granted
    }
    if (k > tr_.reached) {
      tr_.reached = k;
      tr_.since = now();
      checkpoint(k, TrafficCheckpoint::REACHED);
      ask_ahead();
    }
  }

  void fail_active(const std::string & why)
  {
    report(active_->job.task.id, TaskState::FAILED, why);
    RCLCPP_WARN(get_logger(), "task %s failed: %s", active_->job.task.id.c_str(), why.c_str());
    active_.reset();
  }

  // ------------------------------------------------------------------ jack
  // Command the jack to `target` [m] (repeated every cycle, so a lost message does not matter); `done` when joint_states
  // shows it there. False: it did not get there within jack_timeout -> the active task is failed and dropped.
  bool move_jack(double target, const rclcpp::Time & since, bool & done)
  {
    std_msgs::msg::Float64 c;
    c.data = target;
    jack_pub_->publish(c);
    done = have_jack_ && std::abs(jack_pos_ - target) < jack_tol_;
    if (done || (now() - since).seconds() < jack_timeout_) {
      return true;
    }
    char d[160];
    std::snprintf(d, sizeof(d), "jack did not reach %.3f m in %.0f s (%s)", target, jack_timeout_,
      have_jack_ ? ("at " + std::to_string(jack_pos_) + " m").c_str() : "no lift_joint in joint_states");
    RCLCPP_ERROR(get_logger(), "task %s failed: %s", active_->job.task.id.c_str(), d);
    report(active_->job.task.id, TaskState::FAILED, d);
    c.data = 0.0;                                      // do not drive on with a half-raised plate
    jack_pub_->publish(c);
    active_.reset();
    return false;
  }

  void on_joints(const sensor_msgs::msg::JointState & m)
  {
    for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      if (m.name[i] == "lift_joint") {jack_pos_ = m.position[i]; have_jack_ = true;}
    }
  }

  // ------------------------------------------------------------------ inputs / outputs
  void on_status(const std_msgs::msg::String & m)
  {
    try {
      const auto j = nlohmann::json::parse(m.data);
      nav_state_ = j.value("state", "");
      nav_goal_ = j.contains("goal") && j["goal"].is_number() ? j["goal"].get<int>() : -1;
      if (j.contains("pose") && j["pose"].is_array() && j["pose"].size() >= 3) {
        x_ = j["pose"][0]; y_ = j["pose"][1]; yaw_ = j["pose"][2];
        tag_now_ = g_.nearest_tag(x_, y_);
        have_pose_ = true;
      }
      traffic_progress(j);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "bad agv/status: %s", e.what());
    }
  }

  void report(const std::string & id, uint8_t status, const std::string & detail)
  {
    TaskState s;
    s.task_id = id;
    s.robot = name_;
    s.status = status;
    s.detail = detail;
    task_pub_->publish(s);
  }

  void publish_state()
  {
    fms_msgs::msg::RobotState s;
    s.stamp = now();
    s.name = name_;
    s.mode = active_ ? mode_ : "IDLE";
    s.x = x_; s.y = y_; s.yaw = yaw_;
    s.tag = tag_now_;
    s.goal_tag = active_ && active_->k < active_->steps.size() && active_->steps[active_->k].kind == Step::GOTO ?
      active_->steps[active_->k].tag : -1;
    s.battery_soc = soc_;
    s.jack_height = jack_ && have_jack_ ? jack_pos_ : 0.0;
    s.active_task = active_ ? active_->job.task.id : "";
    for (const auto & j : queue_) {s.queue.push_back(j.task.id);}
    state_pub_->publish(s);
  }

  std::string name_;
  fms_common::RobotParams p_;
  fms_common::TagGraph g_;
  std::unique_ptr<fms_task::TaskPlanner> planner_;
  bool greedy_ = false, finish_with_charge_ = true;
  double arrive_tol_ = 0.1;
  bool jack_ = false, have_jack_ = false;
  double jack_height_ = 0.06, jack_time_ = 3.0, jack_timeout_ = 15.0, jack_tol_ = 0.002, jack_pos_ = 0.0;
  int charger_tag_ = -1;
  bool use_traffic_ = true;
  double traffic_radius_ = 0.45, reroute_after_ = 12.0;
  int lookahead_ = 4;
  double pallet_keep_out_ = 1.3;
  struct Traffic
  {
    uint64_t rid = 0;
    std::vector<int> path;            // reserved tags, path[0] = where the robot was when it reserved
    std::size_t reached = 0, granted = 0, sent = 0;   // indices into path
    std::size_t ready = 0;                             // furthest checkpoint reported READY
    bool asked = false;
    rclcpp::Time since{0, 0, RCL_ROS_TIME};          // last progress or grant
    int reroutes = 0;
    std::size_t limit = 0;                             // granted, cut back to keep the gap behind a robot ahead
    bool stand = false;                                // reserved only to stand here (no route to the navigator)
    double radius = 0.45;
  } tr_;
  // reservation ids must keep increasing even when this adapter restarts (the scheduler ignores older ids),
  // so they start at the wall-clock time in ms
  uint64_t rid_ = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count());
  rclcpp::Time last_reannounce_{0, 0, RCL_ROS_TIME};
  struct Other {double x = 0, y = 0; int tag = -1; double t = 0; std::string mode;};
  std::map<std::string, Other> others_;               // other robots: position, nearest tag, when heard (s)
  std::map<std::string, std::vector<int>> others_paths_;   // other robots' reserved paths
  std::map<int, double> blocked_tags_;                // obstacle reported on this tag: until (s)
  std::map<std::pair<int, int>, double> blocked_lanes_;    // ... on this lane (min, max tag): until (s)
  double traffic_radius_loaded_ = 0.60, follow_gap_ = 1.6, congestion_cost_ = 0.8, obstacle_after_ = 4.0,
    obstacle_ttl_ = 60.0, stuck_release_after_ = 20.0, body_front_ = 0.30;
  bool stuck_released_ = false;                       // gave the rest of the reservation back in this standstill
  double obs_seen_t_ = -1e9, obs_d_last_ = -1.0;      // last time / distance the safety stop held the robot for an obstacle
  double slip_t_ = -1e9, obs_d_ = -1.0, obs_t_ = -1e9, blocked_since_ = -1.0, last_obstacle_t_ = -1e9, last_replan_t_ = -1e9;
  std::set<int> pallet_tags_;                         // tags with a standing pallet (from the pallet registry)
  bool carrying_ = false;                             // jack up with a pallet (between LIFT and LOWER)
  std::map<int, rclcpp::Time> leg_seen_;              // pallet leg tag id -> last time the front camera saw it
  int pallet_tag_min_id_ = 401;
  int pallet_tag_max_id_ = 499;                        // pallet leg tags 401-499 (the zones' floor tags start at 501)

  double x_ = 0, y_ = 0, yaw_ = 0, soc_ = 1.0;
  int tag_now_ = -1, nav_goal_ = -1;
  bool have_pose_ = false, have_soc_ = false;
  std::string nav_state_, mode_ = "IDLE";
  std::deque<Job> queue_;
  std::optional<Active> active_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr route_pub_;
  rclcpp::Publisher<fms_msgs::msg::TrafficReservation>::SharedPtr res_pub_;
  rclcpp::Publisher<TrafficCheckpoint>::SharedPtr cp_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr jack_pub_;
  rclcpp::Publisher<fms_msgs::msg::JackEvent>::SharedPtr jack_event_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr under_pallet_pub_, carrying_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr blocked_pub_;
  rclcpp::Publisher<fms_msgs::msg::BidProposal>::SharedPtr bid_pub_;
  rclcpp::Publisher<fms_msgs::msg::RobotState>::SharedPtr state_pub_;
  rclcpp::Publisher<TaskState>::SharedPtr task_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;   // keep them alive
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FleetAdapter>());
  rclcpp::shutdown();
  return 0;
}
