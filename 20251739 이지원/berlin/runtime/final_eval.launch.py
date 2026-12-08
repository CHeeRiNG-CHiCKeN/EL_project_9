"""Container-native evaluation entry; official simulator/race manager unchanged."""
import json
import os
from pathlib import Path
import sys
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def setup(context):
    root = Path(__file__).resolve().parent
    sys.path.insert(0,str(root))
    from frozen_manifest import verify
    verify(root)
    profile = json.loads((root/'eval_profile.json').read_text())
    get = lambda key: LaunchConfiguration(key).perform(context)
    count, seed = int(get('obstacles')), int(get('seed'))
    if count not in (1, 3, 5) or not 0 <= seed < 2**31:
        raise RuntimeError('Supply official obstacle count 1/3/5 and evaluator seed')
    if profile['pose_source'] != 'pf' or profile['planner'] != 'side_fallback':
        raise RuntimeError('Only the frozen PF + Spliner + PP pipeline is supported')
    share = Path(get_package_share_directory('stack_master'))
    env = {k:v for k,v in os.environ.items() if not k.startswith('FORZA_')}
    env.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               FORZA_SPLINE_ADAPTIVE_APPROACH=str(profile['adaptive_spline']).lower(),
               FORZA_SPLINE_JOINT_OBSTACLES=str(profile.get('joint_obstacles',False)).lower(),
               FORZA_SPLINE_GROUP_DISTANCE=str(profile.get('merge_distance',2.0)),
               FORZA_NARROW_PASSAGE=str(profile.get('narrow_passage',False)).lower(),
               FORZA_RANK_CLEARANCE=str(profile.get('rank_clearance_candidates',False)).lower(),
               FORZA_PP_PREVIEW_LATERAL_ACCEL=str(profile['preview_lateral_accel']),
               FORZA_PP_PREVIEW_BRAKING=str(profile['preview_braking']),
               FORZA_PP_TRAILING_GAP=str(profile['trailing_gap']),
               FORZA_INITIAL_POSE=get('initial_pose'))

    def include(package, filename, **arguments):
        return IncludeLaunchDescription(AnyLaunchDescriptionSource(
            str(Path(get_package_share_directory(package))/'launch'/filename)),
            launch_arguments={k:str(v) for k,v in arguments.items()}.items())

    def python(filename, *arguments):
        return ExecuteProcess(cmd=[sys.executable, str(root/filename), *arguments],
                              env=env, output='screen')

    base = IncludeLaunchDescription(AnyLaunchDescriptionSource(str(root/'sensor_base.launch.py')),
                                   launch_arguments={'map_name':'berlin','show_rviz':get('plot')}.items())
    ready = python('wait_localization.py')
    planner = python('spline_side_fallback.py', '--ros-args', '-r', '__node:=spline_planner',
                     '-p', 'evasion_dist:='+str(profile['evasion']),
                     '-p', 'post_apex_0:=1.0', '-p', 'post_apex_1:=1.5', '-p', 'post_apex_2:=2.0',
                     '-p', 'minimum_obstacle_size:=0.0',
                     '-p', 'obstacle_lateral_margin:=0.12',
                     '-p', 'spline_bound_mindist:='+str(profile.get('wall_margin',.25)))
    state = python('static_corridor_state.py', '--ros-args', '--params-file',
                   str(share/'config/state_machine_params.yaml'), '-p', 'mode:=head_to_head',
                   '-p', 'splini_hyst_timer_sec:='+str(profile['switch_delay']))
    controller = python('evaluation_pp.py', '--ros-args', '-r', '__node:=controller',
                        '-p', 'mode:=PP', '-p', 'LU_table:=SIM_linear', '-p', 'mapping:=false')
    race = include('race_manager', 'race_manager_launch.xml', map_name='berlin',
                   seed=seed, num_obstacles=count, plot=get('plot'))
    if profile.get('measured_tracking',False):
        perception=python('measured_tracking.py','--ros-args','--params-file',
                          str(share/'config/opponent_tracker_params.yaml'),
                          '--log-level','warn')
    else:
        perception = include('perception', 'perception_launch.xml',
                             param_file=str(share/'config/opponent_tracker_params.yaml'))
    detect = include('perception_cpp', 'perception_launch.xml',
                     param_file=str(share/'config/opponent_tracker_params_cpp.yaml'))
    monitor = python('evaluation_monitor.py', '--seed', str(seed), '--obstacles', str(count),
                     '--not-before', str(time.time()))

    def after_localization(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Sensor localization failed; controller never started'))]
        guards = []
        required = [planner, state, controller]
        if profile.get('measured_tracking',False):
            required.append(perception)
        for process in required:
            guards.append(RegisterEventHandler(OnProcessExit(target_action=process,
                on_exit=lambda event, ctx: [] if ctx.is_shutdown else [
                    EmitEvent(event=Shutdown(reason='Required driving process exited'))])))
        return [*guards, perception, detect, planner, state,
                TimerAction(period=5.0, actions=[race]),
                TimerAction(period=15.0, actions=[controller, monitor])]

    stop = RegisterEventHandler(OnProcessExit(target_action=monitor,
        on_exit=[EmitEvent(event=Shutdown(reason='Evaluation ended; see recorded score/status'))]))
    return [base, ready, RegisterEventHandler(OnProcessExit(
        target_action=ready, on_exit=after_localization)), stop]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('obstacles', choices=['1', '3', '5']),
        DeclareLaunchArgument('seed', description='Seed provided by evaluator'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='Optional external initial guess as JSON [x,y,yaw]'),
        DeclareLaunchArgument('plot', default_value='true'), OpaqueFunction(function=setup)])
