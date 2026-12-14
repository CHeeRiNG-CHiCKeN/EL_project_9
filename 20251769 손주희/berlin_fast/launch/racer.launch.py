"""Step 3 of 3: the racer (planner + controller). Start after sim.launch.py and
the race manager are running."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from berlin_fast.launch_common import settings


def configure(context):
    s = settings(LaunchConfiguration('map_name').perform(context))
    config, vehicle = s['bridge'], s['vehicle']
    profile = LaunchConfiguration('profile').perform(context)
    defaults = (7.05, 14.2, 8.6) if profile == 'sprint' else (9.8, 9., 7.)

    def setting(key, default):
        raw = LaunchConfiguration(key).perform(context)
        return float(raw) if raw else default

    return [
        Node(package='berlin_fast', executable='racer', output='screen',
             parameters=[{
                 'map_file': str(s['map_file']),
                 'route_file': str(s['directory'] / 'global_waypoints.json'),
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
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='berlin'),
        DeclareLaunchArgument('profile', default_value='stable', choices=['stable', 'sprint']),
        DeclareLaunchArgument('controller', default_value='mppi'),
        DeclareLaunchArgument('open_speed', default_value=''),
        DeclareLaunchArgument('open_lateral_accel', default_value=''),
        DeclareLaunchArgument('open_brake', default_value=''),
        OpaqueFunction(function=configure),
    ])
