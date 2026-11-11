// agv_fms traffic manager: decides which part of its path each AGV may drive, so that no two AGVs ever use the same
// lane or tag at the same time (no head-on meetings on a lane, no two robots entering a crossing together).
//
// It hosts the core's blockade Moderator (fms_traffic::blockade, derived from Open-RMF): every robot reserves its path
// as a list of checkpoints (the tags it will drive over); it reports READY at a checkpoint when it wants to go on and
// REACHED when it got there; the moderator grants each robot a range begin..end of checkpoints it may drive through,
// so that the swept circles (radius) of two robots' granted ranges never overlap, and it avoids gridlocks where it can.
//
// In : /fms/traffic/reservation (TrafficReservation), /fms/traffic/checkpoint (TrafficCheckpoint)
// Out: /fms/traffic/assignment (TrafficAssignment) on every change and once per second
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <fms_msgs/msg/traffic_assignment.hpp>
#include <fms_msgs/msg/traffic_checkpoint.hpp>
#include <fms_msgs/msg/traffic_reservation.hpp>
#include <fms_traffic/blockade/Moderator.hpp>
#include "fms_common/tag_graph.hpp"

using fms_msgs::msg::TrafficAssignment;
using fms_msgs::msg::TrafficCheckpoint;
using fms_msgs::msg::TrafficReservation;
namespace blockade = fms_traffic::blockade;

class TrafficManager : public rclcpp::Node
{
public:
  TrafficManager()
  : Node("fms_traffic_manager")
  {
    g_ = fms_common::load_tag_graph(declare_parameter<std::string>("tag_map_file", ""));
    moderator_ = std::make_unique<blockade::Moderator>(
      [this](std::string s) {RCLCPP_INFO(get_logger(), "moderator: %s", s.c_str());}, nullptr);
    const auto rel = rclcpp::QoS(50).reliable();
    pub_ = create_publisher<TrafficAssignment>("/fms/traffic/assignment", rclcpp::QoS(10).reliable());
    subs_.push_back(create_subscription<TrafficReservation>("/fms/traffic/reservation", rel,
      [this](TrafficReservation::ConstSharedPtr m) {on_reservation(*m);}));
    subs_.push_back(create_subscription<TrafficCheckpoint>("/fms/traffic/checkpoint", rel,
      [this](TrafficCheckpoint::ConstSharedPtr m) {on_checkpoint(*m);}));
    timers_.push_back(create_wall_timer(std::chrono::seconds(1), [this] {publish(true);}));
    RCLCPP_INFO(get_logger(), "traffic manager ready: %zu tags; robots reserve their paths, the moderator grants ranges",
      g_.graph.num_waypoints());
  }

private:
  blockade::ParticipantId id_of(const std::string & robot)
  {
    auto it = ids_.find(robot);
    if (it != ids_.end()) {return it->second;}
    const auto id = ids_.size();
    ids_[robot] = id;
    names_[id] = robot;
    return id;
  }

  void on_reservation(const TrafficReservation & m)
  {
    const auto id = id_of(m.robot);
    if (m.tags.empty()) {
      moderator_->cancel(id, m.reservation_id);
      paths_.erase(m.robot);
      RCLCPP_INFO(get_logger(), "%s: reservation %lu cancelled", m.robot.c_str(), m.reservation_id);
      return publish(false);
    }
    blockade::Writer::Reservation r;
    r.radius = m.radius;
    for (int tag : m.tags) {
      if (!g_.has_tag(tag)) {
        RCLCPP_WARN(get_logger(), "%s: unknown tag %d in reservation - ignored", m.robot.c_str(), tag);
        return;
      }
      r.path.push_back({g_.xy[g_.wp(tag)], g_.map_name, true});
    }
    moderator_->set(id, m.reservation_id, r);
    paths_[m.robot] = m.tags;
    std::ostringstream p;
    for (int t : m.tags) {p << t << " ";}
    RCLCPP_INFO(get_logger(), "%s: reservation %lu: %s", m.robot.c_str(), m.reservation_id, p.str().c_str());
    publish(false);
  }

  void on_checkpoint(const TrafficCheckpoint & m)
  {
    const auto id = id_of(m.robot);
    switch (m.event) {
      case TrafficCheckpoint::READY: moderator_->ready(id, m.reservation_id, m.checkpoint); break;
      case TrafficCheckpoint::REACHED: moderator_->reached(id, m.reservation_id, m.checkpoint); break;
      case TrafficCheckpoint::RELEASE: moderator_->release(id, m.reservation_id, m.checkpoint); break;
      default: return;
    }
    publish(false);
  }

  void publish(bool periodic)
  {
    const auto & a = moderator_->assignments();
    const bool gridlock = moderator_->has_gridlock();
    if (!periodic && a.version() == last_version_ && gridlock == last_gridlock_) {
      return;
    }
    TrafficAssignment out;
    out.stamp = now();
    out.gridlock = gridlock;
    const auto & st = moderator_->statuses();
    std::ostringstream log;
    for (const auto & [id, range] : a.ranges()) {
      const auto & name = names_[id];
      out.robots.push_back(name);
      out.reservation_ids.push_back(st.count(id) ? st.at(id).reservation : 0);
      out.begin.push_back(range.begin);
      out.end.push_back(range.end);
      const auto & p = paths_[name];
      if (!p.empty()) {
        log << name << " " << p[std::min(range.begin, p.size() - 1)] << "->" << p[std::min(range.end, p.size() - 1)] << "  ";
      }
    }
    pub_->publish(out);
    if (a.version() != last_version_ || gridlock != last_gridlock_) {
      RCLCPP_INFO(get_logger(), "granted (tags): %s%s", log.str().c_str(), gridlock ? "  GRIDLOCK" : "");
    }
    last_version_ = a.version();
    last_gridlock_ = gridlock;
  }

  fms_common::TagGraph g_;
  std::unique_ptr<blockade::Moderator> moderator_;
  std::map<std::string, blockade::ParticipantId> ids_;
  std::map<blockade::ParticipantId, std::string> names_;
  std::map<std::string, std::vector<int>> paths_;
  std::size_t last_version_ = static_cast<std::size_t>(-1);
  bool last_gridlock_ = false;
  rclcpp::Publisher<TrafficAssignment>::SharedPtr pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrafficManager>());
  rclcpp::shutdown();
  return 0;
}
