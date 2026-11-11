"""ONE robot of the fleet, from its folder robots/<robot>/ (used by robots/<robot>/<robot>.launch.py and by the fleet launches).

ros2 launch agv_fleet robot.launch.py robot:=agv3   sim:=true nav:=true
sim : robot_state_publisher (frame prefix <robot>/), spawn in the running Gazebo world ON its start tag, ROS<->Gazebo bridge
      (a robot with a jack also gets /<robot>/jack/cmd: std_msgs/Float64, lift height in m)
nav : its navigation stack in namespace /<robot>: tag_detector, tag_localizer, tag_navigator, safety_stop (robots/<robot>/nav_params.yaml)
"""
import os
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    L = lambda k: LaunchConfiguration(k).perform(context)
    share = get_package_share_directory('agv_fleet'); name = L('robot'); rdir = os.path.join(share, 'robots', name)
    robot = yaml.safe_load(open(os.path.join(rdir, 'robot.yaml')))
    fleet = yaml.safe_load(open(os.path.join(share, 'config', 'fleet.yaml')))
    acts = []
    if L('sim').lower() == 'true':
        desc = xacro.process_file(os.path.join(rdir, f'{name}.urdf.xacro')).toxml()
        s, t = robot['start'], f'/{name}'
        jack = [f'{t}/jack/cmd@std_msgs/msg/Float64]ignition.msgs.Double'] if robot.get('jack') else []
        acts += [
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=name, output='log',
                 parameters=[{'robot_description': desc, 'use_sim_time': True, 'frame_prefix': name + '/'}]),
            Node(package='ros_gz_sim', executable='create', name=f'spawn_{name}', output='log',
                 arguments=['-topic', f'{t}/robot_description', '-name', name, '-x', str(s['x']), '-y', str(s['y']), '-z', '0.02', '-Y', str(s['yaw'])]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'bridge_{name}', output='log', parameters=[{'use_sim_time': True}],
                 arguments=[f'{t}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist', f'{t}/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                            f'{t}/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V', f'{t}/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
                            f'{t}/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                            f'{t}/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image', f'{t}/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                            f'{t}/camera_down/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image', f'{t}/camera_down/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo', *jack],
                 remappings=[(f'{t}/tf', '/tf')])]
    if L('nav').lower() == 'true':
        params = os.path.join(rdir, 'nav_params.yaml')
        tag_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
        for exe in ('tag_detector', 'tag_localizer', 'tag_navigator', 'safety_stop'):
            extra = [{'tag_map_file': tag_map}] if exe == 'tag_navigator' else []
            acts.append(Node(package='agv_tag_nav', executable=exe, namespace=name, output='screen', parameters=[params, *extra]))
    return acts


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot'), DeclareLaunchArgument('sim', default_value='true'),
                              DeclareLaunchArgument('nav', default_value='true'), OpaqueFunction(function=launch_setup)])
