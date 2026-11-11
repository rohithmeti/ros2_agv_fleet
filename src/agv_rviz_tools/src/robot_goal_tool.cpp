// "agvN goal" button: RViz's standard 2D Goal Pose tool, but the toolbar label and the arrow colour come from the
// robot named in its Topic (set in the .rviz file), so five buttons for five robots can be told apart.
// Click-drag on the map -> geometry_msgs/PoseStamped on /agvN/goal_pose -> that robot's tag_navigator picks the nearest tag.
#include <map>
#include <string>
#include <QString>
#include <rviz_common/config.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_default_plugins/tools/goal_pose/goal_tool.hpp>
#include <rviz_rendering/objects/arrow.hpp>

namespace agv_rviz_tools
{
class RobotGoalTool : public rviz_default_plugins::tools::GoalTool
{
public:
  void load(const rviz_common::Config & config) override
  {
    GoalTool::load(config);
    auto * p = getPropertyContainer()->subProp("Topic");
    const QString topic = p ? p->getValue().toString() : QString();
    const QString robot = topic.section('/', 1, 1);              // "/agv3/goal_pose" -> "agv3"
    if (robot.isEmpty() || robot == "goal_pose") {
      return;
    }
    setName(robot + " goal");
    // robot body colours (agv1 is black: drawn light grey so it shows on the dark background)
    static const std::map<std::string, std::array<float, 3>> colour = {
      {"agv1", {0.85f, 0.85f, 0.85f}}, {"agv2", {0.9f, 0.1f, 0.1f}}, {"agv3", {0.1f, 0.45f, 1.0f}},
      {"agv4", {0.1f, 0.8f, 0.2f}}, {"agv5", {1.0f, 0.55f, 0.0f}}};
    auto c = colour.find(robot.toStdString());
    if (c != colour.end() && arrow_) {
      arrow_->setColor(c->second[0], c->second[1], c->second[2], 1.0f);
    }
  }
};
}  // namespace agv_rviz_tools

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(agv_rviz_tools::RobotGoalTool, rviz_common::Tool)
