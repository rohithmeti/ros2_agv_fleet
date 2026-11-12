"""The pallet registry alone: ros2 launch fms_bringup pallets.launch.py
Knows where every pallet is (home tags from agv_fleet config/pallets.yaml), logs every pick-up / drop (terminal +
~/.ros/fms_pallet_log.csv), identifies pallets by their leg AprilTags and turns "move pallet" requests into deliveries."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package='fms_pallet_registry', executable='pallet_registry', name='fms_pallet_registry',
                                   output='screen', parameters=[{'use_sim_time': True}])])
