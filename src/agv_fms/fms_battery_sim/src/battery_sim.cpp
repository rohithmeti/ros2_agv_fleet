// agv_fms battery simulator: stands in for the AGV's battery (one per robot, in its namespace).
// Drains with the same power model the fleet adapter uses for its predictions (fms_common::RobotParams):
//   P = ambient + tool + max(0, (m*a + mu*m*g) * v + I * alpha * w)        (no regenerative braking)
// and charges with `battery.charging_current` while the robot stands still on its charger (dock) tag (the charger
// then also powers the robot, so nothing drains).
// In : odom (nav_msgs/Odometry), agv/status (pose, agv_tag_nav JSON)      Out: battery_state (sensor_msgs/BatteryState)
#include <cmath>
#include <nlohmann/json.hpp>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/string.hpp>
#include "fms_common/robot_model.hpp"
#include "fms_common/tag_graph.hpp"

class BatterySim : public rclcpp::Node
{
public:
  BatterySim()
  : Node("battery_sim")
  {
    const auto robot = declare_parameter<std::string>("robot", get_namespace() + 1);
    p_ = fms_common::declare_robot_params(*this);
    soc_ = declare_parameter<double>("initial_soc", 1.0);
    dock_radius_ = declare_parameter<double>("dock_radius", 0.10);
    const auto g = fms_common::load_tag_graph(declare_parameter<std::string>("tag_map_file", ""));
    const int dock = declare_parameter<int>("charger_tag", g.robot_dock.count(robot) ? g.robot_dock.at(robot) : -1);
    if (dock < 0) {throw std::runtime_error("no charger tag for " + robot);}
    dock_ = g.xy[g.wp(dock)];
    pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 10);
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>("odom", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);}));
    subs_.push_back(create_subscription<std_msgs::msg::String>("agv/status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          const auto j = nlohmann::json::parse(m->data);
          if (j.contains("pose") && j["pose"].is_array()) {x_ = j["pose"][0]; y_ = j["pose"][1]; have_pose_ = true;}
        } catch (...) {}
      }));
    timers_.push_back(create_wall_timer(std::chrono::milliseconds(500), [this] {publish();}));
    RCLCPP_INFO(get_logger(), "%s battery: %.2f Ah @ %.0f V, start %.0f%%, charger at (%.2f, %.2f)",
      robot.c_str(), p_.capacity_ah, p_.voltage, 100 * soc_, dock_.x(), dock_.y());
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const rclcpp::Time t(m.header.stamp);
    const double v = m.twist.twist.linear.x, w = m.twist.twist.angular.z;
    if (last_.nanoseconds() > 0) {
      const double dt = (t - last_).seconds();
      if (dt > 0.0 && dt < 1.0) {
        const double a = (v - v_) / dt, al = (w - w_) / dt;
        const double motion = std::max(0.0, (p_.mass * a + p_.friction * p_.mass * 9.81) * std::abs(v) * (std::abs(v) > 1e-3) +
          p_.inertia * al * w);
        const double power = p_.ambient_power + p_.tool_power + motion;               // [W]
        const double capacity_j = p_.voltage * p_.capacity_ah * 3600.0;              // [J]
        docked_ = have_pose_ && std::hypot(x_ - dock_.x(), y_ - dock_.y()) < dock_radius_ && std::abs(v) < 0.01;
        if (docked_) {     // on the charger: it powers the robot and charges the battery (as the planner assumes)
          soc_ += p_.charging_current * dt / (p_.capacity_ah * 3600.0);
        } else {
          soc_ -= power * dt / capacity_j;
        }
        soc_ = std::clamp(soc_, 0.0, 1.0);
      }
    }
    last_ = t; v_ = v; w_ = w;
  }

  void publish()
  {
    sensor_msgs::msg::BatteryState b;
    b.header.stamp = now();
    b.voltage = p_.voltage;
    b.percentage = soc_;
    b.capacity = p_.capacity_ah;
    b.charge = soc_ * p_.capacity_ah;
    b.present = true;
    b.power_supply_status = docked_ ? (soc_ >= 0.999 ? b.POWER_SUPPLY_STATUS_FULL : b.POWER_SUPPLY_STATUS_CHARGING) :
      b.POWER_SUPPLY_STATUS_DISCHARGING;
    pub_->publish(b);
  }

  fms_common::RobotParams p_;
  Eigen::Vector2d dock_;
  double soc_ = 1.0, dock_radius_ = 0.1, x_ = 0, y_ = 0, v_ = 0, w_ = 0;
  bool have_pose_ = false, docked_ = false;
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;   // keep them alive
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatterySim>());
  rclcpp::shutdown();
  return 0;
}
