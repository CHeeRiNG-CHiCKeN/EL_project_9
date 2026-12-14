"""Read ROS graph/parameters and report active autonomy truth dependencies."""
import json
from pathlib import Path
import sys
import time


def main():
    import rclpy
    from rcl_interfaces.srv import GetParameters
    rclpy.init()
    node = rclpy.create_node('evaluation_compliance_audit')
    until = time.monotonic()+3
    while time.monotonic()<until:
        rclpy.spin_once(node,timeout_sec=.1)
    roles = {'sensor_state','sensor_velocity_estimator','sensor_motion_odometry','ekf_filter_node','particle_filter',
             'controller','spline_planner','tracking','detect','state_machine'}
    graph, violations = {}, []
    for name, namespace in node.get_node_names_and_namespaces():
        if name not in roles:
            continue
        topics = node.get_subscriber_names_and_types_by_node(name,namespace)
        graph[name] = [topic for topic, types in topics]
        for topic, types in topics:
            if '_GT' in topic or topic.startswith('/sim_truth'):
                violations.append(name+' subscribes to '+topic)
    parameters = {}
    checks = {'sensor_state':['pose_topic'], 'particle_filter':['odometry_topic'],
              'ekf_filter_node':['odom0','pose0','twist0','imu0'],
              'controller':['mode','hybrid_assist','trailing_gap'],
              'spline_planner':['use_fallback','evasion_dist','max_obs','obs_margin','spline_bound_mindist','path_r_min'],
              'speed_scaler':['global_limit']}
    for name,names in checks.items():
        client = node.create_client(GetParameters,'/'+name+'/get_parameters')
        if not client.wait_for_service(timeout_sec=2):
            parameters[name] = {'unavailable':True}
            continue
        request = GetParameters.Request()
        request.names = names
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        if future.result() is None:
            parameters[name] = {'timeout':True}
            continue
        values = {}
        for key,value in zip(names,future.result().values):
            values[key] = {0:None,1:value.bool_value,2:value.integer_value,
                           3:value.double_value,4:value.string_value}.get(value.type,'array')
        parameters[name] = values
    expected={'sensor_state':{'pose_topic':'/pf/viz/inferred_pose'},
              'particle_filter':{'odometry_topic':'/localization/motion_odom'},
              'ekf_filter_node':{'odom0':None,'pose0':None,'twist0':'/sensors/imu_velocity'},
              'controller':{'mode':'PP'},
              'spline_planner':{'use_fallback':False,'spline_bound_mindist':0.15}}
    for name,fields in expected.items():
        for key,value in fields.items():
            if parameters.get(name,{}).get(key,'MISSING')!=value:
                violations.append('Unexpected parameter '+name+'/'+key)
    report={'autonomy_subscriptions':graph,'parameters':parameters,
            'violations':violations,'passed':not violations,
            'scope':'Active autonomy topic graph and selected parameters; supplied scorer/simulator excluded.'}
    if len(sys.argv)>1:
        Path(sys.argv[1]).write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2),flush=True)
    node.destroy_node()
    rclpy.shutdown()
    if violations:
        raise SystemExit(1)


if __name__=='__main__':
    main()
