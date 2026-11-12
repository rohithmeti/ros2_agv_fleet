"""agv_fms: the whole fleet manager in one terminal (the AGV fleet must be running: agv_fleet fleet.launch.py).

ros2 launch fms_bringup fms.launch.py            [config:=<fms.yaml>]  [battery_sim:=true]  [dashboard:=true]
Starts traffic.launch.py + dispatcher.launch.py + pallets.launch.py + fleet_adapters.launch.py (all robots of agv_fleet config/fleet.yaml)
+ dashboard.launch.py.
The same pieces can be started one per terminal instead (see MANUAL_START.md in the workspace root).
Send tasks:  ros2 run fms_bringup fms_task delivery 12 57      Watch:  ros2 run fms_bringup fms_status  or  http://localhost:8080
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    here = os.path.join(get_package_share_directory('fms_bringup'), 'launch')
    inc = lambda f, args, **kw: IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, f)),
                                                         launch_arguments=args.items(), **kw)
    cfg = LaunchConfiguration('config').perform(context)
    acts = [inc('traffic.launch.py', {}),
            inc('dispatcher.launch.py', {'config': cfg}),
            inc('pallets.launch.py', {}),
            inc('fleet_adapters.launch.py', {'config': cfg, 'battery_sim': LaunchConfiguration('battery_sim').perform(context)}),
            inc('dashboard.launch.py', {}, condition=IfCondition(LaunchConfiguration('dashboard')))]
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(get_package_share_directory('fms_bringup'), 'config', 'fms.yaml')),
        DeclareLaunchArgument('battery_sim', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true'),
        OpaqueFunction(function=setup)])
