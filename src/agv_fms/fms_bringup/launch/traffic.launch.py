"""The traffic scheduler alone: ros2 launch fms_bringup traffic.launch.py
Prints every robot's path reservation and, on every change, which tags each robot may drive to (granted ranges)."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    fleet = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_fleet'), 'config', 'fleet.yaml')))
    tag_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
    return LaunchDescription([Node(package='fms_traffic_manager', executable='traffic_manager', name='fms_traffic_manager',
                                   output='screen', parameters=[{'use_sim_time': True, 'tag_map_file': tag_map}])])
