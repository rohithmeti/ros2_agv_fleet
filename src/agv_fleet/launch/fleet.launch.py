"""EVERYTHING: the world with the whole fleet + every robot's navigation stack.

ros2 launch agv_fleet fleet.launch.py           count:=N   rviz:=false   nav_delay:=40.0   (RViz starts with the navigation)
Each robot starts ON its dock tag in front of its charging station.  Goal: ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share, L = get_package_share_directory('agv_fleet'), LaunchConfiguration
    inc = lambda f, args: IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)), launch_arguments=args.items())
    return LaunchDescription([DeclareLaunchArgument('count', default_value=''), DeclareLaunchArgument('rviz', default_value='true'),
                              DeclareLaunchArgument('nav_delay', default_value='40.0'),
                              inc('fleet_sim.launch.py', {'count': L('count')}),
                              TimerAction(period=L('nav_delay'), actions=[inc('fleet_nav.launch.py', {'count': L('count'), 'rviz': L('rviz')})])])
