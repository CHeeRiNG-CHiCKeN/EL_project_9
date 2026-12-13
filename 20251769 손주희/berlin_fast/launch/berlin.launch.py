from pathlib import Path
import os
import shutil

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def configure(context):
    workspace = Path(get_package_prefix('stack_master')).parents[1]
    profile = LaunchConfiguration('profile').perform(context)
    defaults = (7.05, 14.2, 8.6) if profile == 'sprint' else (9.8, 9., 7.)

    def setting(key, default):
        raw = LaunchConfiguration(key).perform(context)
        return float(raw) if raw else default

    name = LaunchConfiguration('map_name').perform(context)
    directory = workspace / 'stack_master' / 'maps' / name
    map_file = directory / f'{name}.yaml'
    sim = Path(get_package_share_directory('stack_master')) / 'config' / 'SIM'
    config = yaml.safe_load((sim / 'sim.yaml').read_text())['bridge']['ros__parameters']
    vehicle = yaml.safe_load((sim / 'sim_params.yaml').read_text())
    # Optional on Linux. Use a CPU allowed by the container, never a fixed host ID.
    prefix = None
    if LaunchConfiguration('pin_bridge').perform(context).lower() == 'true':
        if hasattr(os, 'sched_getaffinity') and shutil.which('taskset'):
            allowed = sorted(os.sched_getaffinity(0))
            if len(allowed) > 1:
                prefix = f'taskset -c {allowed[-1]}'
    return [
        Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge', prefix=prefix,
             parameters=[str(sim / 'sim.yaml'), {
                 'map_path': str(map_file), 'sim_params': str(sim / 'sim_params.yaml'),
                 'kb_teleop': False,
             }], output='screen'),
        Node(package='berlin_fast', executable='racer', output='screen',
             parameters=[{
                 'map_file': str(map_file),
                 'route_file': str(directory / 'global_waypoints.json'),
                 'initial_pose': [float(config[k]) for k in ('sx', 'sy', 'stheta')],
                 'scan_topic': '/' + config['ego_scan_topic'].lstrip('/'),
                 'drive_topic': '/' + config['ego_drive_topic'].lstrip('/'),
                 'laser_offset': config['scan_distance_to_base_link'],
                 'wheelbase': vehicle['lf'] + vehicle['lr'], 'rear_axle': vehicle['lr'],
                 'profile': profile,
                 'controller': LaunchConfiguration('controller').perform(context),
                 'open_speed': setting('open_speed', defaults[0]),
                 'open_lateral_accel': setting('open_lateral_accel', defaults[1]),
                 'open_brake': setting('open_brake', defaults[2]),
                 'width': vehicle['width'], 'length': vehicle['length'],
             }]),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(map_file)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(Path(get_package_share_directory('berlin_fast')) / 'config' / 'berlin.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='berlin'),
        DeclareLaunchArgument('pin_bridge', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('profile', default_value='stable', choices=['stable', 'sprint']),
        DeclareLaunchArgument('controller', default_value='mppi'),
        DeclareLaunchArgument('open_speed', default_value=''),
        DeclareLaunchArgument('open_lateral_accel', default_value=''),
        DeclareLaunchArgument('open_brake', default_value=''),
        OpaqueFunction(function=configure),
    ])
