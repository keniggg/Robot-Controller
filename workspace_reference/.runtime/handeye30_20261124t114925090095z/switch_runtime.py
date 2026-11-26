"""Switch only hand-eye and its paired local simulation in the current idle stack."""
import hashlib
import ast
import signal
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import time
import urllib.request
import xmlrpc.client

import numpy as np
import rosgraph
import rospy
import tf2_ros
from tf2_msgs.msg import TFMessage
import yaml
from actionlib_msgs.msg import GoalStatusArray
from alicia_flexible_grasp_supervisor.msg import GraspState
from sensor_msgs.msg import Image,JointState
from std_msgs.msg import Bool,Header,String
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

work=Path.cwd()
stage=Path(sys.argv[1])
out=Path(sys.argv[2])
plan=json.loads((stage/'plan.json').read_bytes())
expected_identity=plan['identity']
new_handeye=yaml.safe_load(Path(plan['candidate_config']).read_bytes())['handeye']
assert Path(plan['candidate_calibration'])==Path(new_handeye['calibration_file'])
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(new_handeye['calibration_file'])==expected_identity['handeye_sha256']
socket.setdefaulttimeout(3)
rospy.init_node('handeye30_runtime_switch',anonymous=True,disable_rosout=True)
master=rosgraph.Master(rospy.get_name())
caller=rospy.get_name()
core_unit='alicia-gen36-core-20261124t103541638200z.service'
base_unit=plan['run_id'].replace('_','-')
action_topics=('/alicia_controller/follow_joint_trajectory/status',
               '/hand_controller/follow_joint_trajectory/status')
stop_order=('/grasp_mode_router','/grasp_task_node','/remote_grasp6d_node',
            '/unknown_tabletop_perception','/perception_node','/handeye_transform')
retained=('/alicia_d_driver_node','/bessica_d_hw_interface','/supervisor_camera','/alicia_supervisor_gui',
          '/move_group','/motion_gateway','/robot_state_publisher')
expected_binaries=dict(zip(reversed(stop_order),('handeye_transform_node.py','perception_node.py',
          'unknown_tabletop_perception.py','mode_aware_remote_grasp6d.py','mode_aware_grasp_task.py','mode_router.py')))
event_path=out/'switch_events.jsonl'


def save(file,d):
    with (out/file).open('x') as f:
        json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def event(stage,**kw):
    with event_path.open('a') as f:
        f.write(json.dumps(dict(stage=stage,ns=time.time_ns(),**kw),ensure_ascii=False)+'\n')
    print(stage,flush=True)


def listen(topic,kind,owner=None):
    m=rospy.wait_for_message(topic,kind,timeout=3)
    if owner is not None and (m._connection_header or {}).get('callerid')!=owner:
        raise RuntimeError('unexpected topic owner '+topic)
    return m


def node(name):
    uri=master.lookupNode(name)
    code,_,pid=xmlrpc.client.ServerProxy(uri).getPid(caller)
    if code!=1:
        raise RuntimeError('node PID unavailable '+name)
    proc=Path('/proc')/str(pid)
    return dict(pid=pid,node_uri=uri,start_ticks=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19])


def wait(callback,seconds,reason):
    limit=time.monotonic()+seconds
    while time.monotonic()<limit:
        try:
            v=callback()
        except (OSError,rosgraph.masterapi.Error,xmlrpc.client.Error):
            v=None
        if v:
            return v
        time.sleep(.12)
    raise RuntimeError(reason)


def idle(require_router=True):
    task=listen('/grasp/state',GraspState,'/grasp_task_node')
    assert not task.active
    if require_router:
        status=json.loads(listen('/grasp_mode/status',String,'/grasp_mode_router').data)
        assert not status['active'] and not status['start_reserved'] and not status['pending']
    assert master.getParam('/gui/joint_direct_mode') is True
    for topic in action_topics:
        a=listen(topic,GoalStatusArray,'/bessica_d_hw_interface')
        assert not any(s.status in (0,1,6,7) for s in a.status_list)


def feedback():
    owner='/alicia_d_driver_node'
    epoch=listen('/alicia_d/control_reference_epoch',Header,owner)
    source=listen('/alicia_d/accepted_joint_states',JointState,owner)
    ref=listen('/alicia_d/control_reference',JointState,owner)
    status=listen('/alicia_d/actuation_status',String,owner)
    assert status.data.startswith('CONFIRMED:')
    assert source.header.frame_id=='sdk_measured'
    assert 0<=(rospy.Time.now()-source.header.stamp).to_sec()<.5
    return dict(epoch_ns=epoch.stamp.to_nsec(),sample_ns=source.header.stamp.to_nsec(),
        accepted_q=dict(zip(source.name,source.position)),reference_q=dict(zip(ref.name,ref.position)),actuation=status.data)


def matrix(msg):
    q=msg.rotation
    t=msg.translation
    a=quaternion_matrix([q.x,q.y,q.z,q.w])
    a[:3,3]=[t.x,t.y,t.z]
    return a


def load_health():
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(plan['simulation_url']+'/health',timeout=3) as res:
        return json.load(res)['digital_twin']


def verify_sim_health():
    h=load_health()
    for k,v in dict(ok=True,candidate_model_sha256=expected_identity['model_sha256'],
            candidate_handeye_sha256=expected_identity['handeye_sha256'],
            candidate_pair_sha256=plan['pair_sha256'],ros_sync_joint_states=False,
            compiled_model_xml_sha256=plan['compiled_model_xml_sha256'],
            compiled_gripper_contract_passed=True,
            wrapper_sha256=plan['bindings'][str(Path(plan['sim_root'])/'run_candidate.py')]).items():
        assert h[k]==v, 'wrong simulation health binding '+k
    return h


def image(kind):
    msg=listen('/supervisor/camera/'+kind+'/image_raw',Image,'/supervisor_camera')
    return dict(stamp_ns=msg.header.stamp.to_nsec(),shape=[msg.height,msg.width],encoding=msg.encoding)


def launch_group(names,suffix,original):
    spec={}
    suffix_dir=out/('compute_'+suffix)
    suffix_dir.mkdir()
    for n in reversed(stop_order):
        if n not in names:
            continue
        env=dict(original[n]['env'],ROS_LOG_DIR=str(suffix_dir))
        argv=[a for a in original[n]['argv'] if not a.startswith('__log:=')]
        log=suffix_dir/(n[1:]+'.ros.log')
        spec[n]=dict(env=env,argv=argv+['__log:='+str(log)],cwd=original[n]['cwd'],
            output=str(suffix_dir/(n[1:]+'.log')))
    spec_file=out/('consumer_specs_'+suffix+'.json')
    fd=os.open(spec_file,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    with os.fdopen(fd,'w') as stream:
        json.dump(spec,stream,ensure_ascii=False,indent=2)
    unit=base_unit+'-consumers-'+suffix
    command=['systemd-run','--user','--quiet','--unit='+unit,'--property=Restart=no',
            '--property=BindsTo='+core_unit,'--property=PartOf='+core_unit,'--property=After='+core_unit,
            '/usr/bin/python3','-sB',str(stage/'consumer_group.py'),str(spec_file)]
    subprocess.run(command,check=True,timeout=8)
    return unit+'.service'


def topic_owner(topic,expected):
    return dict(master.getSystemState()[2]).get(topic)==[expected]


prior=json.loads((out/'runtime_before.json').read_bytes())
before_nodes=prior['nodes']
router='/grasp_mode_router'
prior_pid=before_nodes[router]['pid']
assert not Path('/proc',str(prior_pid),'stat').exists()
for n in (*retained,*stop_order[1:]):
    assert node(n)==before_nodes[n],n
try:
    node(router)
except (OSError,rosgraph.masterapi.Error,xmlrpc.client.Error):
    pass
else:
    raise RuntimeError('router has already been replaced')
previous_events=[json.loads(line) for line in event_path.read_text().splitlines()]
assert previous_events[-1]['stage']=='switch_failed' and 'ConnectionRefusedError' in previous_events[-1]['reason']
assert subprocess.run(['systemctl','--user','is-active','--quiet',core_unit]).returncode==0
old_handeye=master.getParam('/handeye')
assert sha(old_handeye['calibration_file'])==plan['old_handeye_sha256']
assert {k for k in old_handeye if old_handeye[k]!=new_handeye[k]}=={'calibration_file','translation_xyz','rotation_xyzw'}
assert set(old_handeye)==set(new_handeye)
urdf=master.getParam('/robot_description')
assert hashlib.sha256(urdf.encode()).hexdigest()==expected_identity['model_sha256']
old_sim=master.getParam('/mujoco_digital_twin/server_url')
assert old_sim=='http://127.0.0.1:8003'
# Prove that the new independent service really loaded its fixed pins before touching the current graph.
health=verify_sim_health()
idle(require_router=False)
before_feedback=feedback()
old_profile=master.getParam('/camera/runtime_profile')
old_selection=master.getParam('/grasp_mode/selection')
assert old_selection['mode']=='unknown' and old_selection['strategy']=='observe_return'
bound_camera_keys=('device','geometry_intrinsics','rectification','mode_depth_preset','geometry_activation_stamp_ns')
old_prediction=master.getParam('/grasp_6d/remote/server_url')
expected_env=('HOME','USER','LOGNAME','PATH','LANG','LC_ALL','PYTHONPATH','PYTHONNOUSERSITE',
 'PYTHONDONTWRITEBYTECODE','PYTHONUNBUFFERED','LD_LIBRARY_PATH','ROS_ROOT','ROS_PACKAGE_PATH','ROS_DISTRO','ROS_VERSION',
 'ROS_PYTHON_VERSION','ROS_ETC_DIR','ROS_MASTER_URI','ROS_IP','ROS_HOSTNAME','ROS_NAMESPACE','ROS_HOME','CMAKE_PREFIX_PATH',
 'PKG_CONFIG_PATH','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MALLOC_TRIM_THRESHOLD_','MALLOC_MMAP_THRESHOLD_','GRASP6D_URL',
 'ALICIA_SESSION_LOG_DIR','ALICIA_EXPERIMENT_STORAGE_BASE','ALICIA_STORAGE_BACKEND','ALICIA_STORAGE_IDENTITY','GRASP_RECORD_ROOT')
original={}
for name in stop_order:
    proc=Path('/proc')/str(before_nodes[name]['pid'])
    if name==router:
        launch_log=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_aligned_restart_20261124t103541638200z/core_ros/cc709f32-e7f2-11f1-afec-9d96e5167fc8/roslaunch-ubuntu-7893.log')
        source=launch_log.read_text().splitlines()
        stem='process[grasp_mode_router-14]: '
        line=lambda marker: next(t.split(marker,1)[1] for t in source if stem+marker in t)
        args=['/usr/bin/python3']+ast.literal_eval(line('start w/ args [')[:-1])
        env=ast.literal_eval(line('env[')[:-1])
        cwd=line('cwd will be [')[:-1]
        assert line('started with pid [')[:-1]==str(prior_pid)
    else:
        args=[os.fsdecode(a) for a in proc.joinpath('cmdline').read_bytes().split(b'\0') if a]
        env=dict(os.fsdecode(i).split('=',1) for i in proc.joinpath('environ').read_bytes().split(b'\0') if b'=' in i)
        cwd=os.readlink(proc/'cwd')
    assert args[0]=='/usr/bin/python3' and Path(args[1]).name==expected_binaries[name], (name,args[:2])
    assert '__name:='+name[1:] in args and work in Path(args[1]).parents
    assert Path(env.get('ALICIA_EXPERIMENT_STORAGE_BASE',str(out.parent.parent)))==out.parent.parent
    original[name]=dict(argv=args,env={k:env[k] for k in expected_env if k in env},cwd=cwd)
    assert rospy.get_param('/gui/joint_direct_mode') is True
save('runtime_before_retry.json',dict(nodes=before_nodes,handeye=old_handeye,simulation_url=old_sim,
    prediction_url=old_prediction,feedback=before_feedback,selection=old_selection,
    camera={k:old_profile[k] for k in bound_camera_keys}))
stopped={router}
new_unit=None
parameter_written=False
try:
    for name in stop_order[1:]:
        assert node(name)==before_nodes[name]
        pid=before_nodes[name]['pid']
        os.kill(pid,signal.SIGINT)
        wait(lambda:not Path('/proc',str(pid),'stat').exists(),18,'approved consumer did not stop '+name)
        stopped.add(name)
        event('consumer_closed',node=name,pid=pid)
    services=dict(master.getSystemState()[2])
    assert all(owner==router for owner in services.get('/grasp/start',[]))
    for n in retained:
        assert node(n)==before_nodes[n],n
    stable=feedback()
    assert stable['epoch_ns']==before_feedback['epoch_ns']
    assert stable['reference_q']==before_feedback['reference_q']
    assert max(abs(stable['accepted_q'][k]-before_feedback['accepted_q'][k]) for k in before_feedback['accepted_q'])<=.004
    parameter_written=True
    master.setParam('/handeye',new_handeye)
    master.setParam('/mujoco_digital_twin/server_url',plan['simulation_url'])
    cutoff=time.time_ns()
    new_unit=launch_group(set(stop_order),'new',original)
    for n in reversed(stop_order):
        fresh=wait(lambda:node(n),22,'reloaded consumer did not register '+n)
        assert fresh['pid']!=before_nodes[n]['pid']
        assert '/'+new_unit in Path('/proc',str(fresh['pid']),'cgroup').read_text()
    wait(lambda:topic_owner('/grasp/start','/grasp_mode_router'),5,'grasp router service missing')
    idle()
    expected=quaternion_matrix(new_handeye['rotation_xyzw'])
    expected[:3,3]=new_handeye['translation_xyz']
    buf=tf2_ros.Buffer()
    listener=tf2_ros.TransformListener(buf)
    static=buf.lookup_transform('tool0','camera_link',rospy.Time(0),rospy.Duration(5))
    delta=float(np.max(np.abs(matrix(static.transform)-expected)))
    assert delta<1e-9
    camera_edges=[]
    def static_packet(message):
        owner=(message._connection_header or {}).get('callerid')
        camera_edges.extend((owner,edge) for edge in message.transforms if edge.child_frame_id=='camera_link')
    static_sub=rospy.Subscriber('/tf_static',TFMessage,static_packet,queue_size=12)
    try:
        wait(lambda:camera_edges,4,'no bound live camera static publisher')
        time.sleep(.35)
        assert all(owner=='/handeye_transform' for owner,_ in camera_edges)
        for _,edge in camera_edges:
            assert edge.header.frame_id=='tool0' and edge.header.stamp.to_nsec()>=cutoff
            assert np.max(np.abs(matrix(edge.transform)-expected))<1e-9
    finally:
        static_sub.unregister()
    tf_owners=dict(master.getSystemState()[0]).get('/tf_static',[])
    assert '/handeye_transform' in tf_owners
    frame=image('color')
    assert frame['stamp_ns']>cutoff
    depth=image('depth')
    assert depth['stamp_ns']>cutoff and depth['shape']==frame['shape']
    t=rospy.Time(*divmod(frame['stamp_ns'],10**9))
    kin=matrix(buf.lookup_transform('base_link','tool0',t,rospy.Duration(2)).transform)
    cam=matrix(buf.lookup_transform('base_link','camera_link',t,rospy.Duration(2)).transform)
    assert np.max(np.abs(kin@expected-cam))<1e-9
    after_feedback=feedback()
    assert after_feedback['epoch_ns']==before_feedback['epoch_ns'] and after_feedback['reference_q']==before_feedback['reference_q']
    q=[after_feedback['accepted_q'][f'Joint{i}'] for i in range(1,7)]
    fk=SerialUrdfFk(urdf,[f'Joint{i}' for i in range(1,7)])
    pose_diff=float(np.max(np.abs(kin-fk(q))))
    assert pose_diff<.004
    after={n:node(n) for n in (*retained,*stop_order)}
    assert all(after[n]==before_nodes[n] for n in retained)
    assert master.getParam('/handeye')==new_handeye
    assert master.getParam('/robot_description')==urdf
    assert master.getParam('/grasp_6d/remote/server_url')==old_prediction
    assert master.getParam('/mujoco_digital_twin/server_url')==plan['simulation_url']
    profile=master.getParam('/camera/runtime_profile')
    assert all(profile[k]==old_profile[k] for k in bound_camera_keys)
    selection=master.getParam('/grasp_mode/selection')
    assert selection['mode']=='unknown' and selection['strategy']=='observe_return'
    health=verify_sim_health()
    save('current_runtime_binding.json',dict(nodes=after,
        parameters={'/grasp_6d/remote/server_url':old_prediction,'/mujoco_digital_twin/server_url':plan['simulation_url']},
        camera={k:profile[k] for k in bound_camera_keys},
        selection=selection,source_cutoff_ns=cutoff,control_epoch_ns=after_feedback['epoch_ns'],
        live_color=frame,live_depth=depth))
    save('DEPLOYMENT_COMPLETED.json',dict(status='runtime_handeye_static_readback_passed',
        model_sha256=expected_identity['model_sha256'],handeye_sha256=expected_identity['handeye_sha256'],
        pair_sha256=plan['pair_sha256'],source_cutoff_ns=cutoff,simulation_health=health,
        static_handeye_tf_error=delta,base_tool_fk_difference=pose_diff,
        control_epoch_preserved=True,retained_nodes=retained,new_consumer_unit=new_unit,
        physical_motion_requested=False,persistent_configuration_written=False))
    event('handeye30_runtime_ready',source_cutoff_ns=cutoff)
except BaseException as error:
    event('switch_failed',reason=repr(error),stopped=sorted(stopped))
    try:
        if new_unit is not None:
            subprocess.run(['systemctl','--user','stop',new_unit],check=True,timeout=16)
        if parameter_written:
            master.setParam('/handeye',old_handeye)
            master.setParam('/mujoco_digital_twin/server_url',old_sim)
        if stopped:
            rollback=launch_group(stopped,'rollback',original)
            for n in stopped:
                wait(lambda:node(n),18,'rollback consumer did not register '+n)
            event('runtime_rolled_back',unit=rollback)
    except BaseException as rollback_error:
        event('rollback_incomplete',reason=repr(rollback_error))
    raise
