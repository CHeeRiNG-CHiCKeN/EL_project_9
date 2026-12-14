"""Run provided simulator unchanged; isolate its truth TF from autonomy."""
from pathlib import Path
import json
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    import yaml
    root = Path(__file__).resolve().parent
    profile = json.loads((root/'eval_profile.json').read_text())
    share = Path(get_package_share_directory('stack_master'))
    map_name = LaunchConfiguration('map_name').perform(context)
    # Same public map directory used by the provided stack_master launch.
    prefix = Path(get_package_share_directory('stack_master')).parents[1]
    map_path = prefix/'..'/'..'/'stack_master'/'maps'/map_name
    sim_yaml = share/'config/SIM/sim.yaml'
    config = yaml.safe_load(sim_yaml.read_text())['bridge']['ros__parameters']
    offset = float(config['scan_distance_to_base_link'])
    bridge = Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge',
                  parameters=[str(sim_yaml), {'map_path':str(map_path/(map_name+'.yaml'))},
                              {'sim_params':str(share/'config/SIM/sim_params.yaml')}],
                  remappings=[('/tf', '/sim_truth/tf')], output='screen')
    particle = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(root/'stable_localize.launch.py')), launch_arguments={
            'map_path':str(map_path), 'map_name':map_name}.items())
    return [bridge, particle,
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(root/'ekf_sensor.yaml')],
             remappings=[('/odometry/filtered','/early_fusion/odom')], output='screen'),
        Node(package='stack_master', executable='global_parameter_node', name='global_parameters',
             parameters=[{'racecar_version':'NUC2','sim':True,'map_path':str(map_path),'use_sim_time':False}]),
        Node(package='global_planner', executable='global_trajectory_publisher', name='global_republisher',
             parameters=[{'map_path':str(map_path)}]),
        Node(package='speed_scaler', executable='speed_scaler', name='speed_scaler',
             parameters=[str(map_path/'speed_scaling.yaml'), {'global_limit':float(profile['scale'])}]),
        Node(package='rviz2', executable='rviz2', name='rviz',
             arguments=['-d','/home/misys/forza_ws/race_stack/forza_rviz.rviz'],
             condition=IfCondition(LaunchConfiguration('show_rviz'))),
        # Executed through Python: these are our own nodes, not simulator edits.
        ExecuteProcess(cmd=[sys.executable,str(root/'sensor_twist.py')],output='screen'),
        ExecuteProcess(cmd=[sys.executable,str(root/'motion_odom.py')],output='screen'),
        ExecuteProcess(cmd=[sys.executable,str(root/'sensor_state.py'),
            '--ros-args','-p','laser_offset:='+str(offset)],output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map_name', default_value='berlin'),
        DeclareLaunchArgument('show_rviz', default_value='false'), OpaqueFunction(function=setup)])
