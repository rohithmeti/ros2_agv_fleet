"""The web dashboard alone: ros2 launch fms_bringup dashboard.launch.py [port:=8080]  -> http://localhost:8080"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8080'),
        Node(package='fms_dashboard', executable='dashboard', name='fms_dashboard', output='screen',
             parameters=[{'use_sim_time': True, 'port': LaunchConfiguration('port')}])])
