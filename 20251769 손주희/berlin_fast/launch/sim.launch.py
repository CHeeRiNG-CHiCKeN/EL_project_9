"""Step 1 of 3: simulator (gym bridge), map server and optional RViz.

Start this first, then the race manager, then racer.launch.py. The bridge must
already be subscribed to /sim/obstacles when the spawner places the obstacles.
"""

import os
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from berlin_fast.launch_common import settings


def configure(context):
    s = settings(LaunchConfiguration('map_name').perform(context))
    sim = s['sim_dir']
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
                 'map_path': str(s['map_file']), 'sim_params': str(sim / 'sim_params.yaml'),
                 'kb_teleop': False,
             }], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(s['map_file'])}]),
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
        OpaqueFunction(function=configure),
    ])
