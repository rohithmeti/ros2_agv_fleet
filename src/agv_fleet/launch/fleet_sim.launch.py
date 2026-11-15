"""The world (config/fleet.yaml) with every robot of the fleet in it - simulation only, no navigation.

ros2 launch agv_fleet fleet_sim.launch.py       count:=N (only the first N robots)
Gazebo's keyboard Teleop panel drives the first robot (/cmd_vel_teleop -> /<first robot>/cmd_vel).
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('agv_fleet')
    fleet = yaml.safe_load(open(os.path.join(share, 'config', 'fleet.yaml')))
    n = LaunchConfiguration('count').perform(context); robots = fleet['robots'][:int(n)] if n else fleet['robots']
    acts = [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
                                     launch_arguments={'gz_args': ['-r ', fleet.get('sim_world', fleet['world'])]}.items()),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge_shared', output='log',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock', '/cmd_vel_teleop@geometry_msgs/msg/Twist[ignition.msgs.Twist'],
                 remappings=[('/cmd_vel_teleop', f'/{robots[0]}/cmd_vel')])]
    for r in robots:
        acts.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
                                             launch_arguments={'robot': r, 'sim': 'true', 'nav': 'false'}.items()))
    print(f"[fleet_sim] {fleet.get('sim_world', fleet['world'])}: {', '.join(robots)}")
    return acts


def generate_launch_description():
    desc = get_package_share_directory('my_bot_description')
    res = os.path.dirname(desc) + ':' + os.path.join(desc, 'worlds') + ':' + os.path.join(desc, 'models')
    if 'IGN_GAZEBO_RESOURCE_PATH' in os.environ: res = os.environ['IGN_GAZEBO_RESOURCE_PATH'] + ':' + res
    return LaunchDescription([SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', res), DeclareLaunchArgument('count', default_value=''),
                              OpaqueFunction(function=launch_setup)])
