"""Navigation for every robot of the fleet (the simulator must be running: fleet_sim.launch.py).

ros2 launch agv_fleet fleet_nav.launch.py       count:=N   rviz:=true
Shared: tag_map_node (one map frame, static TF map -> tag_N). Per robot: its stack from robots/<robot>/nav_params.yaml.
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('agv_fleet')
    fleet = yaml.safe_load(open(os.path.join(share, 'config', 'fleet.yaml')))
    n = LaunchConfiguration('count').perform(context); robots = fleet['robots'][:int(n)] if n else fleet['robots']
    tag_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
    acts = [Node(package='agv_tag_nav', executable='tag_map_node', name='tag_map', output='screen',
                 parameters=[{'use_sim_time': True, 'tag_map_file': tag_map}])]
    for r in robots:
        acts.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
                                             launch_arguments={'robot': r, 'sim': 'false', 'nav': 'true'}.items()))
    acts.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log', parameters=[{'use_sim_time': True}],
                     arguments=['-d', os.path.join(share, 'rviz', 'fleet.rviz')], condition=IfCondition(LaunchConfiguration('rviz'))))
    print(f"[fleet_nav] {', '.join(robots)}; tag map {fleet['tag_map']}")
    return acts


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('count', default_value=''), DeclareLaunchArgument('rviz', default_value='false'),
                              OpaqueFunction(function=launch_setup)])
