"""Team Shin Yunsu stack, with shared PF/sensor and official evaluation infrastructure."""
import json,os,sys,time
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,IncludeLaunchDescription,OpaqueFunction,RegisterEventHandler,TimerAction,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory,get_package_prefix

def setup(context):
 root=Path(__file__).resolve().parent;sys.path.insert(0,str(root))
 from frozen_manifest import verify
 verify(root)
 p=json.loads((root/'eval_profile.json').read_text());assert p['planner']=='yunsu_full' and p['pose_source']=='pf'
 get=lambda k:LaunchConfiguration(k).perform(context)
 count,seed=int(get('obstacles')),int(get('seed'));assert count in [1,3,5]
 share=Path(get_package_share_directory('stack_master'))
 env={k:v for k,v in os.environ.items() if not k.startswith('FORZA_')}
 env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',TF_NUM_INTRAOP_THREADS='1',TF_NUM_INTEROP_THREADS='1',FORZA_INITIAL_POSE=get('initial_pose'))
 def python(name,*args):return ExecuteProcess(cmd=[sys.executable,str(root/name),*args],env=env,output='screen')
 def native(package,exe,*args):return ExecuteProcess(cmd=[str(Path(get_package_prefix(package))/'lib'/package/exe),*args],env=env,output='screen')
 def include(package,name,**args):return IncludeLaunchDescription(AnyLaunchDescriptionSource(str(Path(get_package_share_directory(package))/'launch'/name)),launch_arguments={k:str(v) for k,v in args.items()}.items())
 base=IncludeLaunchDescription(AnyLaunchDescriptionSource(str(root/'sensor_base.launch.py')),launch_arguments={'map_name':'berlin','show_rviz':get('plot')}.items())
 ready=python('wait_localization.py')
 state=native('state_machine','state_machine','--ros-args','-r','__node:=state_machine','--params-file',str(share/'config/state_machine_params.yaml'),'-p','mode:=head_to_head')
 planner=native('spline_planner','spline_planner','--ros-args','-r','__node:=spline_planner','-p','spline_bound_mindist:=0.21','-p','obs_margin:=0.22','-p','viz_candidates:=false','-p','evasion_alat_max:=4.6','-p','evasion_brake:=4.5')
 controller=native('controller_cpp','controller_manager_cpp','--ros-args','-r','__node:=controller','-p','mode:=PP','-p','LU_table:=SIM_linear','-p','mapping:=false','-r','/drive:=/drive_pp')
 tln=native('ofc','tln_inference','--ros-args','-r','__node:=tln_inference','-p','drive_publish_enabled:=true','-p','drive_topic:=/drive_tln')
 mux=python('guarded_mux.py','--ros-args','-r','__node:=drive_mux')
 tracking=native('perception','tracking','--ros-args','--params-file',str(share/'config/opponent_tracker_params.yaml'))
 detect=include('perception_cpp','perception_launch.xml',param_file=str(share/'config/opponent_tracker_params_cpp.yaml'))
 race=include('race_manager','race_manager_launch.xml',map_name='berlin',seed=seed,num_obstacles=count,plot=get('plot'))
 monitor=python('evaluation_monitor.py','--seed',str(seed),'--obstacles',str(count),'--not-before',str(time.time()))
 def after_ready(event,context):
  if event.returncode!=0:return [EmitEvent(event=Shutdown(reason='PF initialization failed'))]
  required=[state,planner,controller,tln,mux,tracking]
  def guard(event,ctx):return [] if ctx.is_shutdown else [EmitEvent(event=Shutdown(reason='Required team stack process exited'))]
  guards=[RegisterEventHandler(OnProcessExit(target_action=x,on_exit=guard)) for x in required]
  return [*guards,tracking,detect,planner,state,tln,TimerAction(period=5.0,actions=[race]),TimerAction(period=15.0,actions=[controller,mux,monitor])]
 stop=RegisterEventHandler(OnProcessExit(target_action=monitor,on_exit=[EmitEvent(event=Shutdown(reason='Official attempt finished'))]))
 return [base,ready,RegisterEventHandler(OnProcessExit(target_action=ready,on_exit=after_ready)),stop]
def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument('obstacles',choices=['1','3','5']),DeclareLaunchArgument('seed'),DeclareLaunchArgument('initial_pose',default_value=''),DeclareLaunchArgument('plot',default_value='true'),OpaqueFunction(function=setup)])
