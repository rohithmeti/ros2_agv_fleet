"""agv3 alone: spawn it in the running world and start its navigation stack.

ros2 launch agv_fleet agv3.launch.py          sim:=false (navigation only)   nav:=false (robot only)
Goal:  ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"     Home (its dock tag): "{data: 303}"
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    robot_launch = os.path.join(get_package_share_directory('agv_fleet'), 'launch', 'robot.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'), DeclareLaunchArgument('nav', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch),
                                 launch_arguments={'robot': 'agv3', 'sim': LaunchConfiguration('sim'), 'nav': LaunchConfiguration('nav')}.items())])
