// agv_fms fleet adapter: one per AGV (run in the robot's namespace, e.g. /agv3).
//
//  * BIDDING  : on /fms/bid_notice it predicts, with the fms_task planner, what the new task would cost this robot
//               (finish time of its whole queue, battery on the way, automatic recharging) and answers /fms/bid_proposal.
//  * QUEUE    : on /fms/task_assignment for this robot it re-plans its queue with the new task (the planner may add
//               charging stops) and keeps the order.
//  * EXECUTION: runs the queue step by step: GOTO tag (agv/goal_node -> agv_tag_nav), WAIT, CHARGE (until the battery
//               simulator / real battery reports the recharge level).
//  * STATE    : /fms/robot_state (1 Hz) and /fms/task_state on every change.
// In : agv/status (agv_tag_nav JSON), battery_state (sensor_msgs/BatteryState), /fms/bid_notice, /fms/task_assignment
// Out: agv/goal_node, /fms/bid_proposal, /fms/robot_state, /fms/task_state
#include <deque>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <fms_msgs/msg/bid_notice.hpp>
#include <fms_msgs/msg/bid_proposal.hpp>
#include <fms_msgs/msg/robot_state.hpp>
#include <fms_msgs/msg/task.hpp>
#include <fms_msgs/msg/task_assignment.hpp>
#include <fms_msgs/msg/task_state.hpp>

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
namespace req = fms_task::requests;

namespace
{
struct Step
{
  enum Kind {GOTO, WAIT, CHARGE} kind;
  int tag = -1;          // GOTO
  double seconds = 0.0;  // WAIT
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

    g_ = fms_common::load_tag_graph(map_file);
    if (!g_.robot_dock.count(name_)) {
      throw std::runtime_error("tag map has no dock (charger) tag for robot " + name_);
    }
    charger_tag_ = declare_parameter<int>("charger_tag", g_.robot_dock.at(name_));
    planner_ = make_planner();

    goal_pub_ = create_publisher<std_msgs::msg::Int32>("agv/goal_node", 10);
    bid_pub_ = create_publisher<fms_msgs::msg::BidProposal>("/fms/bid_proposal", 10);
    state_pub_ = create_publisher<fms_msgs::msg::RobotState>("/fms/robot_state", 10);
    task_pub_ = create_publisher<TaskState>("/fms/task_state", rclcpp::QoS(50).reliable());

    subs_.push_back(create_subscription<std_msgs::msg::String>("agv/status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {on_status(*m);}));
    subs_.push_back(create_subscription<sensor_msgs::msg::BatteryState>("battery_state", 10,
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr m) {soc_ = m->percentage; have_soc_ = true;}));
    subs_.push_back(create_subscription<fms_msgs::msg::BidNotice>("/fms/bid_notice", rclcpp::QoS(10).reliable(),
      [this](fms_msgs::msg::BidNotice::ConstSharedPtr m) {on_bid_notice(*m);}));
    subs_.push_back(create_subscription<fms_msgs::msg::TaskAssignment>("/fms/task_assignment", rclcpp::QoS(10).reliable(),
      [this](fms_msgs::msg::TaskAssignment::ConstSharedPtr m) {on_assignment(*m);}));

    timers_.push_back(create_wall_timer(std::chrono::milliseconds(200), [this] {execute();}));
    timers_.push_back(create_wall_timer(std::chrono::seconds(1), [this] {publish_state();}));
    RCLCPP_INFO(get_logger(), "%s: %zu tags, %zu lanes (both directions), charger tag %d, battery %.2f Ah @ %.0f V",
      name_.c_str(), g_.graph.num_waypoints(), g_.graph.num_lanes(), charger_tag_, p_.capacity_ah, p_.voltage);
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

  fms_task::ConstRequestPtr make_request(const Task & t, std::string & why) const
  {
    const auto start = t.earliest_start.sec == 0 && t.earliest_start.nanosec == 0 ?
      fms_common::to_fms(now()) : fms_common::to_fms(rclcpp::Time(t.earliest_start, RCL_ROS_TIME));
    const auto prio = t.priority > 0 ? fms_task::BinaryPriorityScheme::make_high_priority() : nullptr;
    const auto wait = std::chrono::duration_cast<fms_traffic::Duration>(std::chrono::duration<double>(t.wait_s));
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
    }
    Task t = active_->job.task;
    t.id = t.id + "#rest";
    t.earliest_start = builtin_interfaces::msg::Time();
    if (gotos.empty()) {
      t.type = Task::GOTO; t.tags = {tag_now_};
    } else {
      t.type = Task::DELIVERY; t.tags = {gotos.front(), gotos.back()}; t.wait_s = wait / 2.0;
    }
    return make_request(t, why);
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
      s.push_back({Step::GOTO, g_.tag(del->pickup_waypoint())});
      s.push_back({Step::WAIT, -1, secs(del->pickup_wait())});
      s.push_back({Step::GOTO, g_.tag(del->dropoff_waypoint())});
      s.push_back({Step::WAIT, -1, secs(del->dropoff_wait())});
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
    if (!active_) {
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
    }
    if (done) {
      ++a.k;
      a.goal_sent = false;
      a.step_start = now();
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
  int charger_tag_ = -1;

  double x_ = 0, y_ = 0, yaw_ = 0, soc_ = 1.0;
  int tag_now_ = -1, nav_goal_ = -1;
  bool have_pose_ = false, have_soc_ = false;
  std::string nav_state_, mode_ = "IDLE";
  std::deque<Job> queue_;
  std::optional<Active> active_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr goal_pub_;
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
