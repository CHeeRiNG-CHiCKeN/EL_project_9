"""One PF node and public-map server, without truth inputs."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root=Path(__file__).resolve().parent
    folder=Path(LaunchConfiguration('map_path').perform(context))
    name=LaunchConfiguration('map_name').perform(context)
    candidates=[folder/(name+'_orig.yaml'),folder/(name+'.yaml')]
    map_yaml=next(p for p in candidates if p.is_file())
    config=Path(get_package_share_directory('particle_filter'))/'config/localize.yaml'
    return [Node(package='nav2_map_server',executable='map_server',name='map_server',
                 parameters=[{'yaml_filename':str(map_yaml),'use_sim_time':False}],output='screen'),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_localization',
                 parameters=[{'use_sim_time':False,'autostart':True,'node_names':['map_server']}],output='screen'),
            ExecuteProcess(cmd=[sys.executable,str(root/'stable_particle_filter.py'),'--ros-args',
                                '--params-file',str(config),'-p',
                                'odometry_topic:=/localization/motion_odom',
                                '-p','angle_step:=18','-p','max_particles:=2000',
                                '-p','motion_dispersion_theta:=0.03'],output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map_path'),DeclareLaunchArgument('map_name'),
                              OpaqueFunction(function=setup)])
