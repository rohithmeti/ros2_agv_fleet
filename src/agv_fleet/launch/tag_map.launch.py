"""The shared tag map alone (map -> tag_N TF, /agv/graph). Needed once when the robots' navigation is started one by one:

ros2 launch agv_fleet tag_map.launch.py
ros2 launch agv_fleet robot.launch.py robot:=agv1 sim:=false     # then each robot's navigation, one terminal each
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    fleet = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_fleet'), 'config', 'fleet.yaml')))
    tag_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
    return LaunchDescription([Node(package='agv_tag_nav', executable='tag_map_node', name='tag_map', output='screen',
                                   parameters=[{'use_sim_time': True, 'tag_map_file': tag_map}])])
