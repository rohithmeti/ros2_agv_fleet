#include "fms_common/robot_model.hpp"
#include <stdexcept>
#include <fms_traffic/geometry/Circle.hpp>
#include <fms_battery/agv/BatterySystem.hpp>
#include <fms_battery/agv/MechanicalSystem.hpp>
#include <fms_battery/agv/PowerSystem.hpp>
#include <fms_battery/agv/SimpleMotionPowerSink.hpp>
#include <fms_battery/agv/SimpleDevicePowerSink.hpp>

namespace fms_common
{
RobotParams declare_robot_params(rclcpp::Node & n)
{
  RobotParams p;
  auto d = [&n](const std::string & name, double def) {return n.declare_parameter<double>(name, def);};
  p.v_max = d("v_max", p.v_max);
  p.a_max = d("a_max", p.a_max);
  p.w_max = d("w_max", p.w_max);
  p.alpha_max = d("alpha_max", p.alpha_max);
  p.footprint_radius = d("footprint_radius", p.footprint_radius);
  p.vicinity_radius = d("vicinity_radius", p.vicinity_radius);
  p.voltage = d("battery.voltage", p.voltage);
  p.capacity_ah = d("battery.capacity_ah", p.capacity_ah);
  p.charging_current = d("battery.charging_current", p.charging_current);
  p.mass = d("mass", p.mass);
  p.inertia = d("inertia", p.inertia);
  p.friction = d("friction", p.friction);
  p.ambient_power = d("ambient_power", p.ambient_power);
  p.tool_power = d("tool_power", p.tool_power);
  p.threshold_soc = d("threshold_soc", p.threshold_soc);
  p.recharge_soc = d("recharge_soc", p.recharge_soc);
  return p;
}

std::shared_ptr<const fms_traffic::agv::Planner> make_planner(const TagGraph & g, const RobotParams & p)
{
  using namespace fms_traffic;
  const agv::VehicleTraits traits(
    {p.v_max, p.a_max}, {p.w_max, p.alpha_max},
    Profile(geometry::make_final_convex<geometry::Circle>(p.footprint_radius),
            geometry::make_final_convex<geometry::Circle>(p.vicinity_radius)));
  return std::make_shared<agv::Planner>(
    agv::Planner::Configuration(g.graph, traits), agv::Planner::Options(nullptr));
}

fms_task::Parameters make_task_parameters(std::shared_ptr<const fms_traffic::agv::Planner> planner, const RobotParams & p)
{
  using namespace fms_battery::agv;
  const auto battery = BatterySystem::make(p.voltage, p.capacity_ah, p.charging_current);
  const auto mech = MechanicalSystem::make(p.mass, p.inertia, p.friction);
  const auto ambient = PowerSystem::make(p.ambient_power);
  if (!battery || !mech || !ambient) {
    throw std::invalid_argument("invalid battery / mechanical / ambient power parameters (all must be > 0)");
  }
  auto motion = std::make_shared<SimpleMotionPowerSink>(*battery, *mech);
  auto ambient_sink = std::make_shared<SimpleDevicePowerSink>(*battery, *ambient);
  std::shared_ptr<SimpleDevicePowerSink> tool_sink;
  if (p.tool_power > 0.0) {
    tool_sink = std::make_shared<SimpleDevicePowerSink>(*battery, *PowerSystem::make(p.tool_power));
  }
  return fms_task::Parameters(planner, *battery, motion, ambient_sink, tool_sink);
}

fms_task::Constraints make_constraints(const RobotParams & p)
{
  return fms_task::Constraints(p.threshold_soc, p.recharge_soc, true);
}
}  // namespace fms_common
