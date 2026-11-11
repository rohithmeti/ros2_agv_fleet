// agv_fms dispatcher: receives tasks, auctions each one among the fleet adapters, awards it to the best bid.
//
//  submit (service /fms/submit_task or topic /fms/task_request)
//    -> BidNotice on /fms/bid_notice -> every adapter answers a BidProposal (/fms/bid_proposal)
//    -> after all known robots answered (or window_s) the evaluator picks the winner
//    -> TaskAssignment on /fms/task_assignment (the winner queues it) + TaskState ASSIGNED / FAILED
// One auction at a time (tasks wait in order), so every bid is computed on the latest queues.
// Evaluators: quickest_finish (earliest predicted finish of the new task), least_added_cost (smallest increase of the
// robot's queue cost), least_cost (smallest queue cost).
#include <deque>
#include <map>
#include <set>
#include <sstream>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <fms_msgs/msg/bid_notice.hpp>
#include <fms_msgs/msg/bid_proposal.hpp>
#include <fms_msgs/msg/robot_state.hpp>
#include <fms_msgs/msg/task.hpp>
#include <fms_msgs/msg/task_assignment.hpp>
#include <fms_msgs/msg/task_state.hpp>
#include <fms_msgs/srv/submit_task.hpp>

using fms_msgs::msg::BidProposal;
using fms_msgs::msg::Task;
using fms_msgs::msg::TaskState;

namespace
{
const char * type_name(uint8_t t)
{
  switch (t) {
    case Task::DELIVERY: return "delivery";
    case Task::PATROL: return "patrol";
    case Task::CHARGE: return "charge";
    case Task::GOTO: return "goto";
  }
  return "?";
}
const char * status_name(uint8_t s)
{
  static const char * n[] = {"QUEUED", "BIDDING", "ASSIGNED", "ACTIVE", "COMPLETED", "FAILED", "CANCELLED"};
  return s < 7 ? n[s] : "?";
}
}  // namespace

class Dispatcher : public rclcpp::Node
{
public:
  Dispatcher()
  : Node("fms_dispatcher")
  {
    window_ = declare_parameter<double>("bid_window_s", 2.0);
    evaluator_ = declare_parameter<std::string>("evaluator", "quickest_finish");
    if (evaluator_ != "quickest_finish" && evaluator_ != "least_added_cost" && evaluator_ != "least_cost") {
      throw std::invalid_argument("evaluator must be quickest_finish, least_added_cost or least_cost");
    }
    const auto rel = rclcpp::QoS(10).reliable();
    notice_pub_ = create_publisher<fms_msgs::msg::BidNotice>("/fms/bid_notice", rel);
    assign_pub_ = create_publisher<fms_msgs::msg::TaskAssignment>("/fms/task_assignment", rel);
    state_pub_ = create_publisher<TaskState>("/fms/task_state", rclcpp::QoS(50).reliable());
    subs_.push_back(create_subscription<BidProposal>("/fms/bid_proposal", rel, [this](BidProposal::ConstSharedPtr m) {on_bid(*m);}));
    subs_.push_back(create_subscription<fms_msgs::msg::RobotState>("/fms/robot_state", 10,
      [this](fms_msgs::msg::RobotState::ConstSharedPtr m) {robots_seen_[m->name] = now();}));
    subs_.push_back(create_subscription<TaskState>("/fms/task_state", rclcpp::QoS(50).reliable(), [this](TaskState::ConstSharedPtr m) {
        if (m->status >= TaskState::ACTIVE) {
          RCLCPP_INFO(get_logger(), "task %s on %s: %s %s", m->task_id.c_str(), m->robot.c_str(),
          status_name(m->status), m->detail.c_str());
        }
      }));
    subs_.push_back(create_subscription<Task>("/fms/task_request", rel, [this](Task::ConstSharedPtr m) {submit(*m);}));
    srv_ = create_service<fms_msgs::srv::SubmitTask>("/fms/submit_task",
      [this](const std::shared_ptr<fms_msgs::srv::SubmitTask::Request> rq,
      std::shared_ptr<fms_msgs::srv::SubmitTask::Response> rs) {
        rs->task_id = submit(rq->task);
        rs->accepted = true;
        rs->message = "queued for auction (" + std::to_string(pending_.size()) + " waiting)";
      });
    timers_.push_back(create_wall_timer(std::chrono::milliseconds(100), [this] {tick();}));
    RCLCPP_INFO(get_logger(), "dispatcher ready: evaluator %s, bid window %.1f s", evaluator_.c_str(), window_);
  }

private:
  std::string submit(Task t)
  {
    if (t.id.empty()) {
      t.id = "task_" + std::to_string(++counter_);
    }
    pending_.push_back(t);
    publish_state(t.id, "", TaskState::QUEUED, type_name(t.type));
    return t.id;
  }

  std::set<std::string> active_robots() const
  {
    std::set<std::string> r;
    for (const auto & [name, t] : robots_seen_) {
      if ((now() - t).seconds() < 5.0) {r.insert(name);}
    }
    return r;
  }

  void tick()
  {
    if (!auction_ && !pending_.empty()) {               // open the next auction
      auction_ = Auction{pending_.front(), {}, std::chrono::steady_clock::now(), active_robots()};
      pending_.pop_front();
      fms_msgs::msg::BidNotice n;
      n.task = auction_->task;
      n.window_s = window_;
      notice_pub_->publish(n);
      publish_state(n.task.id, "", TaskState::BIDDING, std::to_string(auction_->expected.size()) + " robots asked");
      return;
    }
    if (!auction_) {
      return;
    }
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - auction_->opened).count();
    bool all = !auction_->expected.empty();
    for (const auto & r : auction_->expected) {all = all && auction_->bids.count(r);}
    if (all || age > window_) {
      close_auction();
    }
  }

  void on_bid(const BidProposal & b)
  {
    if (auction_ && b.task_id == auction_->task.id) {
      auction_->bids[b.robot] = b;
    }
  }

  double score(const BidProposal & b) const
  {
    if (evaluator_ == "least_added_cost") {return b.new_cost - b.prev_cost;}
    if (evaluator_ == "least_cost") {return b.new_cost;}
    return rclcpp::Time(b.finish_time).seconds();      // quickest_finish
  }

  void close_auction()
  {
    const auto & t = auction_->task;
    const BidProposal * best = nullptr;
    std::ostringstream table;
    table << "auction " << t.id << " (" << type_name(t.type) << ", tags";
    for (int g : t.tags) {table << " " << g;}
    table << ") evaluator " << evaluator_ << ":\n";
    for (const auto & [robot, b] : auction_->bids) {
      if (b.feasible) {
        char line[200];
        std::snprintf(line, sizeof(line),
          "    %-6s from tag %4d  battery %3.0f%% -> %3.0f%%  queue %u  cost %7.1f -> %7.1f s (+%6.1f)  finish t=%.1f s\n",
          robot.c_str(), b.start_tag, 100 * b.start_soc, 100 * b.finish_soc, b.queue_length, b.prev_cost, b.new_cost,
          b.new_cost - b.prev_cost, rclcpp::Time(b.finish_time).seconds());
        table << line;
        if (!best || score(b) < score(*best)) {best = &b;}
      } else {
        table << "    " << robot << ": no bid (" << b.reason << ")\n";
      }
    }
    for (const auto & r : auction_->expected) {
      if (!auction_->bids.count(r)) {table << "    " << r << ": no answer within " << window_ << " s\n";}
    }
    if (best) {
      table << "  -> winner " << best->robot;
      fms_msgs::msg::TaskAssignment a;
      a.task = t;
      a.robot = best->robot;
      assign_pub_->publish(a);
      publish_state(t.id, best->robot, TaskState::ASSIGNED, "won the auction");
    } else {
      table << "  -> no robot can do it";
      publish_state(t.id, "", TaskState::FAILED, "no feasible bid");
    }
    RCLCPP_INFO(get_logger(), "%s", table.str().c_str());
    auction_.reset();
  }

  void publish_state(const std::string & id, const std::string & robot, uint8_t status, const std::string & detail)
  {
    TaskState s;
    s.task_id = id;
    s.robot = robot;
    s.status = status;
    s.detail = detail;
    state_pub_->publish(s);
  }

  struct Auction
  {
    Task task;
    std::map<std::string, BidProposal> bids;
    std::chrono::steady_clock::time_point opened;
    std::set<std::string> expected;
  };

  double window_ = 2.0;
  std::string evaluator_;
  std::size_t counter_ = 0;
  std::deque<Task> pending_;
  std::optional<Auction> auction_;
  std::map<std::string, rclcpp::Time> robots_seen_;
  rclcpp::Publisher<fms_msgs::msg::BidNotice>::SharedPtr notice_pub_;
  rclcpp::Publisher<fms_msgs::msg::TaskAssignment>::SharedPtr assign_pub_;
  rclcpp::Publisher<TaskState>::SharedPtr state_pub_;
  rclcpp::Service<fms_msgs::srv::SubmitTask>::SharedPtr srv_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;   // keep them alive
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Dispatcher>());
  rclcpp::shutdown();
  return 0;
}
