// agv_fms fleet adapter: one per AGV (run in the robot's namespace, e.g. /agv3).
//
//  * BIDDING  : on /fms/bid_notice it predicts, with the fms_task planner, what the new task would cost this robot
//               (finish time of its whole queue, battery on the way, automatic recharging) and answers /fms/bid_proposal.
//  * QUEUE    : on /fms/task_assignment for this robot it re-plans its queue with the new task (the planner may add
//               charging stops) and keeps the order.
//  * EXECUTION: runs the queue step by step: GOTO tag (agv/goal_node -> agv_tag_nav), WAIT, CHARGE (until the battery
//               simulator / real battery reports the recharge level), and on a robot with a jack (parameter `jack`)
//               LIFT at the pickup tag / LOWER at the dropoff tag of a delivery (jack/cmd, checked on joint_states).
//  * STATE    : /fms/robot_state (1 Hz) and /fms/task_state on every change.
// In : agv/status (agv_tag_nav JSON), battery_state (sensor_msgs/BatteryState), /fms/bid_notice, /fms/task_assignment,
//      joint_states (sensor_msgs/JointState: lift_joint = jack height, only with a jack)
// Out: agv/goal_node, /fms/bid_proposal, /fms/robot_state, /fms/task_state, jack/cmd (std_msgs/Float64: height in m)
//  * TRAFFIC  : with the traffic scheduler running (use_traffic), a GOTO is driven as a reservation: the adapter plans the
//               tag path, reserves it (/fms/traffic/reservation), sends its navigator only the tags the scheduler grants
//               (agv/route_cmd, extended while driving), reports every tag reached (/fms/traffic/checkpoint) and, at the
//               goal, keeps holding that one tag. Waiting too long (a parked robot, a gridlock) -> re-route around the
//               tags other robots stand on. Without a scheduler it falls back to a plain goal (agv/goal_node).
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
    subs_.push_back(create_subscription<fms_msgs::msg::RobotState>("/fms/robot_state", 10,
      [this](fms_msgs::msg::RobotState::ConstSharedPtr m) {if (m->name != name_) {others_[m->name] = m->tag;}}));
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
            if (id >= pallet_tag_min_id_) {leg_seen_[id] = now();}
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
    timers_.push_back(create_wall_timer(std::chrono::seconds(1), [this] {publish_state();}));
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
      queue_.pop_front();
      report(j.task.id, TaskState::ACTIVE, "started");
    }
    auto & a = *active_;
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
    m.radius = traffic_radius_;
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
    if (tr_.path.size() != 1 || tr_.path[0] != tag) {
      reserve({tag}, false);
    }
  }

  // one GOTO under traffic control; false = no path (task failed)
  bool goto_traffic(Active & a, int target, bool & done)
  {
    if (!a.goal_sent) {                                // plan and reserve the path
      tr_.reroutes = 0;
      auto path = g_.shortest_path(tag_now_, target, no_go(target));
      if (path.empty()) {
        fail_active("no path from tag " + std::to_string(tag_now_) + " to " + std::to_string(target));
        return false;
      }
      reserve(path, true);
      a.goal_sent = true;
      a.step_start = now();
      mode_ = "MOVING";
      RCLCPP_INFO(get_logger(), "%s: reserved path to %d (%zu tags)", a.job.task.id.c_str(), target, path.size());
      return true;
    }
    const auto & xy = g_.xy[g_.wp(target)];
    const bool there = std::hypot(xy.x() - x_, xy.y() - y_) < arrive_tol_;
    if (there && (tr_.path.size() == 1 || (nav_state_ == "ARRIVED" && nav_goal_ == target))) {
      done = true;
      hold(target);
      return true;
    }
    // the navigator forgot the route (restarted) or the robot is not where the reservation says: plan again from here
    const bool off_path = std::find(tr_.path.begin(), tr_.path.end(), tag_now_) == tr_.path.end();
    if ((nav_state_ == "IDLE" || off_path) && tr_.granted > tr_.reached && (now() - tr_.since).seconds() > 5.0) {
      RCLCPP_WARN(get_logger(), "navigator idle / robot off its reserved path at tag %d: planning again", tag_now_);
      a.goal_sent = false;
      return true;
    }
    // a pallet was put down on the way (or the robot picked one up) after this path was planned: plan around it now
    {
      const auto avoid = no_go(target);
      for (std::size_t i = tr_.reached + 1; i + 1 < tr_.path.size(); ++i) {
        if (avoid.count(tr_.path[i])) {
          auto path = g_.shortest_path(tr_.path[tr_.reached], target, avoid);
          if (!path.empty()) {
            RCLCPP_WARN(get_logger(), "a pallet now stands near tag %d on my path: re-planning (%zu tags)", tr_.path[i], path.size());
            reserve(path, true);
          }
          return true;
        }
      }
    }
    const bool waiting = tr_.granted <= tr_.reached && tr_.reached + 1 < tr_.path.size();
    mode_ = waiting ? "WAIT_TRAFFIC" : nav_state_ == "BLOCKED" ? "BLOCKED" : nav_state_ == "LOST" ? "LOST" : "MOVING";
    // waiting for the same tag too long: re-route around the tags other robots stand on (and the one we wait for)
    if (waiting && (now() - tr_.since).seconds() > reroute_after_ + 3.0 * robot_index() && tr_.reroutes < 3) {
      std::set<int> avoid = no_go(target);
      avoid.insert(tr_.path[tr_.reached + 1]);
      for (const auto & [n, t] : others_) {if (t >= 0) {avoid.insert(t);}}
      auto path = g_.shortest_path(tr_.path[tr_.reached], target, avoid);
      tr_.reroutes++;
      tr_.since = now();
      if (!path.empty() && path != std::vector<int>(tr_.path.begin() + tr_.reached, tr_.path.end())) {
        RCLCPP_WARN(get_logger(), "waited %.0f s for tag %d: re-routing around it (%zu tags)", reroute_after_,
          tr_.path[tr_.reached + 1], path.size());
        const int r = tr_.reroutes;
        reserve(path, true);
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
      if (tr_.granted > tr_.sent && tr_.granted > tr_.reached) {
        std_msgs::msg::Int32MultiArray cmd;
        cmd.data.assign(tr_.path.begin() + tr_.reached, tr_.path.begin() + tr_.granted + 1);
        route_pub_->publish(cmd);
        tr_.sent = tr_.granted;
        tr_.since = now();
      }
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
  } tr_;
  // reservation ids must keep increasing even when this adapter restarts (the scheduler ignores older ids),
  // so they start at the wall-clock time in ms
  uint64_t rid_ = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count());
  rclcpp::Time last_reannounce_{0, 0, RCL_ROS_TIME};
  std::map<std::string, int> others_;                 // other robots -> the tag they are at
  std::set<int> pallet_tags_;                         // tags with a standing pallet (from the pallet registry)
  bool carrying_ = false;                             // jack up with a pallet (between LIFT and LOWER)
  std::map<int, rclcpp::Time> leg_seen_;              // pallet leg tag id -> last time the front camera saw it
  int pallet_tag_min_id_ = 401;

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
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr under_pallet_pub_;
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
