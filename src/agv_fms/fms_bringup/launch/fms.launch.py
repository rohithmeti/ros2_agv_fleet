"""agv_fms: the fleet manager for the running AGV fleet (agv_fleet fleet.launch.py must be running).

ros2 launch fms_bringup fms.launch.py            [config:=<fms.yaml>]  [battery_sim:=true]
Starts: the dispatcher; per robot (agv_fleet config/fleet.yaml): its fleet adapter + its battery simulator.
Send tasks:  ros2 run fms_bringup fms_task delivery 12 57      Watch:  ros2 run fms_bringup fms_status
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    cfg_file = LaunchConfiguration('config').perform(context)
    cfg = yaml.safe_load(open(cfg_file))
    fleet = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_fleet'), 'config', 'fleet.yaml')))
    tag_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
    common = {'use_sim_time': True, 'tag_map_file': tag_map}
    acts = [Node(package='fms_dispatcher', executable='dispatcher', name='fms_dispatcher', output='screen',
                 parameters=[{'use_sim_time': True}, cfg['dispatcher']])]
    sim = LaunchConfiguration('battery_sim').perform(context) == 'true'
    for r in fleet['robots']:
        acts.append(Node(package='fms_fleet_adapter', executable='fleet_adapter', namespace=r, name='fleet_adapter',
                         output='screen', parameters=[common, cfg['robot'], {'robot': r}]))
        if sim:
            acts.append(Node(package='fms_battery_sim', executable='battery_sim', namespace=r, name='battery_sim',
                             output='screen',
                             parameters=[common, {k: v for k, v in cfg['robot'].items()
                                                  if k not in ('return_to_charger_when_idle', 'arrive_tolerance')},
                                         {'robot': r, 'initial_soc': float(cfg.get('initial_soc', {}).get(r, 1.0))}]))
    print(f"[fms] dispatcher + {len(fleet['robots'])} fleet adapters ({', '.join(fleet['robots'])}), tag map {fleet['tag_map']}")
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(get_package_share_directory('fms_bringup'), 'config', 'fms.yaml')),
        DeclareLaunchArgument('battery_sim', default_value='true'),
        OpaqueFunction(function=setup)])
