"""The fleet adapters of all AGVs (one per robot, each with its simulated battery) in one terminal.

ros2 launch fms_bringup fleet_adapters.launch.py                  [robots:=agv1,agv3]  [battery_sim:=true]  [config:=<fms.yaml>]
Every line of output starts with the robot's namespace, e.g. [agv3.fleet_adapter]: bids, assignments, task progress.
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    cfg = yaml.safe_load(open(LaunchConfiguration('config').perform(context)))
    fleet = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_fleet'), 'config', 'fleet.yaml')))
    wanted = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    robots = wanted or fleet['robots']
    for r in robots:
        if r not in fleet['robots']:
            raise RuntimeError(f"robot '{r}' is not in agv_fleet config/fleet.yaml: {fleet['robots']}")
    common = {'use_sim_time': True,
              'tag_map_file': os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])}
    sim = LaunchConfiguration('battery_sim').perform(context) == 'true'
    model = {k: v for k, v in cfg['robot'].items()
             if k not in ('return_to_charger_when_idle', 'arrive_tolerance') and not k.startswith('jack_')}
    jack = bool(fleet.get('jack', False))        # the fleet's robots have a lift plate: deliveries lift and lower
    acts = []
    for r in robots:
        acts.append(Node(package='fms_fleet_adapter', executable='fleet_adapter', namespace=r, name='fleet_adapter',
                         output='screen', parameters=[common, cfg['robot'], {'robot': r, 'jack': jack}]))
        if sim:
            acts.append(Node(package='fms_battery_sim', executable='battery_sim', namespace=r, name='battery_sim', output='screen',
                             parameters=[common, model, {'robot': r, 'initial_soc': float(cfg.get('initial_soc', {}).get(r, 1.0))}]))
    print(f"[fms] fleet adapters: {', '.join(robots)}" + (' (+ simulated batteries)' if sim else ''))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='', description='comma separated, empty = all robots of the fleet'),
        DeclareLaunchArgument('battery_sim', default_value='true'),
        DeclareLaunchArgument('config', default_value=os.path.join(get_package_share_directory('fms_bringup'), 'config', 'fms.yaml')),
        OpaqueFunction(function=setup)])
