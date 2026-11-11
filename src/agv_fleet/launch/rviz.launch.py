"""RViz for the running fleet (use it in its own terminal).

ros2 launch agv_fleet rviz.launch.py                  # map, tag graph, robots, routes, one goal button per robot
ros2 launch agv_fleet rviz.launch.py view:=showcase   # + lidar, TF frames, every robot's front camera with TF overlay (heavier)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    rviz_dir = os.path.join(get_package_share_directory('agv_fleet'), 'rviz')
    cfg = PythonExpression(["'", rviz_dir, "/fleet_showcase.rviz' if '", LaunchConfiguration('view'),
                            "' == 'showcase' else '", rviz_dir, "/fleet.rviz'"])
    return LaunchDescription([
        DeclareLaunchArgument('view', default_value='fleet', description='fleet | showcase'),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', cfg], parameters=[{'use_sim_time': True}])])
