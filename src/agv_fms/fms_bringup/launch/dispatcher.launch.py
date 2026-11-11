"""The task allocator alone: dispatcher (auctions). ros2 launch fms_bringup dispatcher.launch.py [config:=<fms.yaml>]"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    cfg = yaml.safe_load(open(LaunchConfiguration('config').perform(context)))
    return [Node(package='fms_dispatcher', executable='dispatcher', name='fms_dispatcher', output='screen',
                 parameters=[{'use_sim_time': True}, cfg['dispatcher']])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(get_package_share_directory('fms_bringup'), 'config', 'fms.yaml')),
        OpaqueFunction(function=setup)])
