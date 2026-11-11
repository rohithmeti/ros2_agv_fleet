// agv_fms: one AGV's physical model (motion limits, footprint, battery, power use) read from ROS parameters,
// turned into the planner/battery objects of the core libraries. Shared by the fleet adapter (prediction)
// and the battery simulator (the "real" battery), so both use the same numbers.
#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <fms_traffic/Time.hpp>
#include <fms_traffic/agv/Planner.hpp>
#include <fms_task/Parameters.hpp>
#include <fms_task/Constraints.hpp>
#include "fms_common/tag_graph.hpp"

namespace fms_common
{
struct RobotParams
{
  // motion (must match the navigator: agv_tag_nav tag_navigator v_max / w_max)
  double v_max = 0.6, a_max = 0.4, w_max = 1.0, alpha_max = 2.0;
  double footprint_radius = 0.40, vicinity_radius = 0.55;    // [m] circle around the 0.60 x 0.515 m body
  // battery
  double voltage = 24.0, capacity_ah = 0.5, charging_current = 5.0;   // [V], [Ah], [A]
  double mass = 25.0, inertia = 1.0, friction = 0.02;                // [kg], [kg m^2], rolling friction coefficient
  double ambient_power = 40.0, tool_power = 0.0;                     // [W] electronics + sensors, lift device
  double threshold_soc = 0.2, recharge_soc = 1.0;                    // go charging below threshold; charge up to recharge
};

// declares the parameters (defaults above) on the node and reads them
RobotParams declare_robot_params(rclcpp::Node & node);

// the route planner over the tag graph for this vehicle
std::shared_ptr<const fms_traffic::agv::Planner> make_planner(const TagGraph & g, const RobotParams & p);

// everything fms_task's TaskPlanner needs to predict time and battery of a robot's tasks
fms_task::Parameters make_task_parameters(std::shared_ptr<const fms_traffic::agv::Planner> planner, const RobotParams & p);
fms_task::Constraints make_constraints(const RobotParams & p);

// ROS time (simulation time when use_sim_time) <-> core library time (both = nanoseconds since the same zero)
inline fms_traffic::Time to_fms(const rclcpp::Time & t)
{
  return fms_traffic::Time(std::chrono::nanoseconds(t.nanoseconds()));
}
inline rclcpp::Time to_ros(fms_traffic::Time t)
{
  return rclcpp::Time(std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(), RCL_ROS_TIME);
}
}  // namespace fms_common
