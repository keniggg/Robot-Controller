"""Camera-only diagnostic transition, with manual/idle and source identity checks."""
import argparse
from collections import deque
import hashlib
import http.client
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xmlrpc.client

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
E = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
F = E/'ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1'
OUT = F/'depth_stage_probe_r3'
ENTRY = W/'.runtime/depth_stage_camera_entry_20261022.py'
VISION = 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision'


def require(value, reason):
    if not value:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(path, value):
    require(os.path.ismount('/media/zhuyupei/SanStand'), 'SanStand unavailable')
    path = Path(path)
    require(E.resolve() in path.resolve().parents, 'external evidence path required')
    with path.open('x') as stream:
        os.chmod(path, 0o600)
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    return digest(path)


def identity(pid):
    p = Path('/proc')/str(pid)
    fields = (p/'stat').read_text().rsplit(')', 1)[1].split()
    require(fields[0] != 'Z', 'process is zombie')
    return dict(pid=int(pid), start_ticks=fields[19], parent_pid=int(fields[1]))


def alive(row):
    try:
        current = identity(row['pid'])
        # Reparenting does not release SDK ownership. Keep parent_pid as
        # provenance, but only PID and start time identify the live process.
        return (current['pid'] == row['pid']
                and current['start_ticks'] == row['start_ticks'])
    except (OSError, RuntimeError):
        return False


class Transport(xmlrpc.client.Transport):
    def make_connection(self, host):
        return http.client.HTTPConnection(host, timeout=2.)


class Monitor:
    def __init__(self):
        import rospy
        import rosgraph
        from sensor_msgs.msg import JointState, Image
        from std_msgs.msg import Bool, String, Header
        from actionlib_msgs.msg import GoalStatusArray
        from alicia_flexible_grasp_supervisor.msg import GraspState
        self.rospy = rospy
        rospy.init_node('finite_depth_stage_session', anonymous=True)
        self.master = rosgraph.Master(rospy.get_name())
        self.lock, self.values, self.joints = threading.Lock(), {}, deque(maxlen=80)
        self.subs = []
        self.images = deque(maxlen=1200)
        for kind, topic in [('color','/supervisor/camera/color/image_raw'),
                            ('depth','/supervisor/camera/depth/image_raw')]:
            self.subs.append(rospy.Subscriber(topic, Image,
                lambda m,k=kind:self.receive_image(k,m), queue_size=3, buff_size=4*1024*1024))
        for key, topic, kind in [
            ('joint','/alicia_d/accepted_joint_states',JointState),
            ('manual','/gui/joint_direct_mode',Bool), ('task','/grasp/state',GraspState),
            ('epoch','/alicia_d/control_reference_epoch',Header),
            ('mode','/grasp_mode/status',String),('actuation','/alicia_d/actuation_status',String),
            ('arm','/alicia_controller/follow_joint_trajectory/status',GoalStatusArray),
            ('hand','/hand_controller/follow_joint_trajectory/status',GoalStatusArray)]:
            self.subs.append(rospy.Subscriber(topic,kind,lambda m,k=key:self.receive(k,m),queue_size=80))

    def receive_image(self, kind, msg):
        row = dict(kind=kind,stamp_ns=msg.header.stamp.to_nsec(),width=msg.width,
            height=msg.height,encoding=msg.encoding,step=msg.step,is_bigendian=msg.is_bigendian,
            pixel_sha256=hashlib.sha256(msg.data).hexdigest(),
            caller=msg._connection_header.get('callerid'),received_ns=time.time_ns())
        with self.lock:
            self.images.append(row)

    def receive(self, key, msg):
        with self.lock:
            self.values[key] = (time.monotonic(),msg)
            if key == 'joint' and (not self.joints or msg.header.stamp != self.joints[-1].header.stamp):
                self.joints.append(msg)

    def sample(self):
        deadline = time.monotonic()+4.
        while time.monotonic()<deadline:
            with self.lock:
                if len(self.values)==8 and len(self.joints)>=20:
                    break
            time.sleep(.025)
        with self.lock:
            values=dict(self.values); joints=list(self.joints)[-20:]
        require(len(values)==8 and len(joints)==20, 'missing idle evidence')
        now = self.rospy.Time.now().to_nsec()
        stamps=[m.header.stamp.to_nsec() for m in joints]
        owners=dict(joint='/alicia_d_driver_node',epoch='/alicia_d_driver_node',
            actuation='/alicia_d_driver_node',manual='/alicia_supervisor_gui',task='/grasp_task_node',
            mode='/grasp_mode_router',arm='/bessica_d_hw_interface',hand='/bessica_d_hw_interface')
        require(all(m._connection_header.get('callerid')==owners[k] for k,(_,m) in values.items()),'state owner differs')
        require(all(b>a for a,b in zip(stamps,stamps[1:])) and 0<=now-stamps[-1]<250_000_000,'SDK feedback stale/unordered')
        names=list(joints[-1].name)
        require(all(m.header.frame_id=='sdk_measured' and list(m.name)==names and len(m.position)==len(names) for m in joints),'SDK layout differs')
        spans=[max(m.position[i] for m in joints)-min(m.position[i] for m in joints) for i in range(len(names))]
        require(names and all(0<=v<=.004 for v in spans),'joints moving')
        require(values['manual'][1].data is True and self.master.getParam('/gui/joint_direct_mode') is True,'manual mode required')
        require(not values['task'][1].active and time.monotonic()-values['task'][0]<2.,'task active/stale')
        router=json.loads(values['mode'][1].data)
        require(not any(router.get(k) for k in ('active','start_reserved','pending')),'router active')
        for key in ('arm','hand'):
            msg=values[key][1]
            require(0<=now-msg.header.stamp.to_nsec()<2_000_000_000 and not any(g.status in (0,1,6,7) for g in msg.status_list),'action active/stale')
        return dict(recorded_ns=time.time_ns(),names=names,positions=list(joints[-1].position),
            spans=spans,stamps_ns=stamps,epoch_ns=values['epoch'][1].stamp.to_nsec(),
            manual=True,task_active=False,actions_active=False,router=router,
            actuation_status=values['actuation'][1].data,
            actuation_confirmation_not_required_for_camera_only_diagnostic=True,
            selection=self.master.getParam('/grasp_mode/selection'))

    def node(self, name):
        uri=self.master.lookupNode(name)
        response=xmlrpc.client.ServerProxy(uri,transport=Transport()).getPid(self.rospy.get_name())
        require(response[0]==1,'node getPid failed')
        return identity(response[2])

    def close(self):
        for sub in self.subs:
            sub.unregister()


def preserved(plan, monitor):
    for name,row in plan['preserved'].items():
        require(alive(row) and monitor.node(name)==row,'preserved process changed: '+name)


def configuration_contract(cfg):
    runtime=cfg.get('runtime_profile', {})
    return dict(configuration={k:v for k,v in cfg.items() if k!='runtime_profile'},
        runtime={k:runtime.get(k) for k in ('sdk_version','device','color_intrinsics',
            'native_depth_intrinsics','depth_to_color_extrinsics','alignment',
            'geometry_intrinsics','geometry_intrinsics_source','depth_scale_m_per_unit',
            'depth_filters','rectification','mode_depth_preset')})


def unit_pid(unit):
    result=subprocess.run(['systemctl','--user','show',unit,'--property=MainPID','--value'],
        capture_output=True,text=True,timeout=4.)
    if result.returncode or not result.stdout.strip().isdigit(): return None
    pid=int(result.stdout.strip())
    if not pid:return None
    try:return identity(pid)
    except (OSError,RuntimeError):return None


def owned_unit_camera(phase):
    intent=OUT/phase/'launch_intent.json'
    if not intent.exists():return None
    unit=json.loads(intent.read_text())['unit']
    row=unit_pid(unit)
    if row is None:return None
    argv=(Path('/proc')/str(row['pid'])/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
    require(str(ENTRY) in argv and str(OUT/'plan.json') in argv and digest(OUT/'plan.json') in argv,
            'unit process is not this camera session')
    require(('--production' in argv)==(phase=='restored'),'unit camera phase mismatch')
    return row


def stop_camera(row):
    require(alive(row),'camera identity changed before stop')
    os.kill(row['pid'],signal.SIGINT)
    deadline=time.monotonic()+12.
    while alive(row) and time.monotonic()<deadline:time.sleep(.05)
    require(not alive(row),'camera has not exited; no second SDK owner started')


def stop_probe_unit():
    """Cancel this exact unit, including a pending start, before restoration."""
    intent=OUT/'probe/launch_intent.json'
    if not intent.exists():return
    unit=json.loads(intent.read_text())['unit']
    def properties():
        result=subprocess.run(['systemctl','--user','show',unit,
            '--property=LoadState,ActiveState,SubState,MainPID,Job,ExecStart'],
            capture_output=True,text=True,timeout=4.)
        data=dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
        require(data.get('LoadState') in ('loaded','not-found'),'cannot determine probe unit state')
        return data
    state=properties()
    row=owned_unit_camera('probe')
    if state['LoadState']=='loaded':
        require(str(ENTRY) in state.get('ExecStart','') and str(OUT/'plan.json') in state['ExecStart'],
                'probe service source differs')
        result=subprocess.run(['systemctl','--user','stop',unit],capture_output=True,text=True,timeout=20.)
        require(result.returncode==0,'probe service did not stop')
    final=properties()
    require(final.get('MainPID','0')=='0' and not final.get('Job') and
        (final['LoadState']=='not-found' or final.get('ActiveState') in ('inactive','failed')),
        'probe unit still active or has a pending job')
    require(row is None or not alive(row),'probe process still alive after unit stop')
    save(OUT/'probe/unit_stopped.json',dict(unit=unit,before=state,after=final,process=row))


def require_camera_absent(monitor,known_uris):
    import rosgraph
    try:uri=monitor.master.lookupNode('/supervisor_camera')
    except rosgraph.MasterError:return
    require(uri in known_uris,'an unexpected camera registration appeared')
    # A crashed owned node may leave a stale master registration. Only its
    # previously verified URI is accepted; a master connection failure is not.
    try:
        response=xmlrpc.client.ServerProxy(uri,transport=Transport()).getPid(monitor.rospy.get_name())
    except (OSError,xmlrpc.client.ProtocolError):return
    require(False,'camera registration still responds: '+str(response[0]))


def launch(plan, production):
    phase='restored' if production else 'probe'
    out=OUT/phase
    out.mkdir(exist_ok=True);(out/'ros').mkdir(exist_ok=True)
    unit='alicia-depth-stage-'+phase+'-'+str(time.time_ns())
    args=['systemd-run','--user','--collect','--unit='+unit,
        '--property=Type=exec','--property=Restart=no',
        '--property=KillSignal=SIGINT','--property=TimeoutStopSec=12','--property=SendSIGKILL=no',
        '--property=StandardOutput=append:'+str(out/'stdout.log'),
        '--property=StandardError=append:'+str(out/'stderr.log'),
        plan['interpreter'],'-B',str(ENTRY),'--plan',str(OUT/'plan.json'),
        '--sha256',digest(OUT/'plan.json')]
    if production:args.append('--production')
    save(out/'launch_intent.json',dict(unit=unit,phase=phase,args=args,recorded_ns=time.time_ns()))
    result=subprocess.run(args,capture_output=True,text=True,timeout=10.)
    save(out/'launch.json',dict(unit=unit,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    require(result.returncode==0,'camera service did not launch')
    return unit


def validate_control(plan,monitor):
    preserved(plan,monitor)
    require({key:monitor.master.getParam('/perception/'+key) for key in
        ('depth_min_m','depth_max_m')}==plan['perception_depth_range'],
        'camera perception range dependency changed')
    now=monitor.sample();before=plan['before']
    require(now['selection']==before['selection'] and now['epoch_ns']==before['epoch_ns'],
            'control reference changed')
    require(now['names']==before['names'] and
        max(abs(a-b) for a,b in zip(now['positions'],before['positions']))<=.004,'pose changed')
    return now


def wait_ready(plan,monitor,phase,known_uris=None):
    deadline=time.monotonic()+28.
    last_error=None
    while time.monotonic()<deadline:
        try:
            row=owned_unit_camera(phase)
            require(row is not None and monitor.node('/supervisor_camera')==row,'camera/unit registration pending')
            startup=json.loads((OUT/phase/'source_start.json').read_text())
            require(startup['pid']==row['pid'] and startup['plan_sha256']==digest(OUT/'plan.json'),
                    'camera source receipt differs')
            if known_uris is not None:
                known_uris.add(monitor.master.lookupNode('/supervisor_camera'))
            cfg=monitor.master.getParam('/camera')
            require(configuration_contract(cfg)==plan['configuration_contract'],'effective camera configuration differs')
            activation=int(cfg['runtime_profile']['geometry_activation_stamp_ns'])
            now=monitor.rospy.Time.now().to_nsec()
            with monitor.lock:images=list(monitor.images)
            pairs={}
            for item in images:
                if (item['caller']=='/supervisor_camera' and item['stamp_ns']>=activation
                        and 0<=now-item['stamp_ns']<1_000_000_000):
                    pairs.setdefault(item['stamp_ns'],{})[item['kind']]=item
            complete=[pair for pair in pairs.values() if set(pair)=={'color','depth'}]
            require(complete,'fresh synchronized RGB-D pending')
            fresh=complete[-1]
            require(all(r['width']==cfg['width'] and r['height']==cfg['height']
                and r['encoding']==('bgr8' if k=='color' else '16UC1')
                for k,r in fresh.items()),'camera image layout differs')
            for topic in (cfg['color_topic'],cfg['depth_topic']):
                publishers=dict(monitor.master.getSystemState()[0]).get(topic,[])
                require(publishers==['/supervisor_camera'],'camera publisher is not unique')
            state=validate_control(plan,monitor)
            result=dict(passed=True,phase=phase,new_camera=row,images=fresh,state=state,
                        camera_configuration=cfg,node_uri=monitor.master.lookupNode('/supervisor_camera'),
                        production_source_restored=phase=='restored')
            save(OUT/phase/'registered.json',result)
            return result
        except Exception as exc:last_error=repr(exc)
        time.sleep(.1)
    raise RuntimeError('camera readiness timed out: '+str(last_error))


def current_camera(monitor):
    try:return monitor.node('/supervisor_camera')
    except Exception:return None


def prepare(monitor):
    OUT.mkdir()
    acceptance=F/'compute_owner_update_r1/accept_r1/result.json'
    require(digest(acceptance)=='c5953e464dc746607a7c54f3bf55141a9861f081b1f4bb13106a5f6f568e12a7','core acceptance changed')
    accepted=json.loads(acceptance.read_text())
    nodes=dict(accepted['preserved'],**accepted['targets']);old=nodes.pop('/supervisor_camera')
    require(monitor.node('/supervisor_camera')==old,'camera identity changed')
    p=Path('/proc')/str(old['pid'])
    argv=(p/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
    require(argv[1]==str(W/'devel/lib/alicia_flexible_grasp_supervisor/camera_node.py'),'unexpected camera entry')
    env=dict(item.decode().split('=',1) for item in (p/'environ').read_bytes().split(b'\0') if b'=' in item)
    candidate=W/'.runtime/depth_stage_probe_candidate'/VISION
    sources=[ENTRY,Path(__file__),candidate/'realsense_manager.py',candidate/'depth_stage_probe.py',
        Path(argv[1]),W/'src/alicia_flexible_grasp_supervisor/scripts/camera_node.py']
    sources+=list((W/VISION).glob('*.py'))
    cfg=monitor.master.getParam('/camera')
    sources.append(Path(cfg['mode_depth_preset']['baseline_path']))
    sdk_libraries=sorted({line.split()[-1] for line in (p/'maps').read_text().splitlines()
                          if ('pyrealsense2' in line or 'librealsense' in line)
                          and line.split()[-1].startswith('/')})
    require(sdk_libraries,'original camera SDK library source unavailable')
    sources.extend(Path(path) for path in sdk_libraries)
    # Include the user's independent subscriber in the preserved identities.
    subscribers=monitor.master.getSystemState()[1]
    for topic,names in subscribers:
        if topic in (cfg['color_topic'],cfg['depth_topic']):
            for name in names:
                if name not in nodes and name not in ('/supervisor_camera',monitor.rospy.get_name()):
                    nodes[name]=monitor.node(name)
    plan=dict(kind='same_pair_camera_only_probe',output=str(OUT),old_camera=old,preserved=nodes,
        old_camera_uri=monitor.master.lookupNode('/supervisor_camera'),
        environment=env,cwd=os.readlink(str(p/'cwd')),interpreter=argv[0],entry=argv[1],ros_args=argv[2:],
        sources={str(s):digest(s) for s in sources},manager=str(candidate/'realsense_manager.py'),
        probe_module=str(candidate/'depth_stage_probe.py'),camera_configuration=cfg,
        configuration_contract=configuration_contract(cfg),before=monitor.sample(),
        perception_depth_range={key:monitor.master.getParam('/perception/'+key)
            for key in ('depth_min_m','depth_max_m')},sdk_libraries=sdk_libraries,
        core_acceptance=str(acceptance),core_acceptance_sha256=digest(acceptance),
        motion_commands_sent=False,mode_changes_sent=False,preset_changed=False,
        camera_only=True,automatic_production_restore=True)
    preserved(plan,monitor)
    save(OUT/'plan.json',plan)
    print(json.dumps(dict(prepared=True,path=str(OUT/'plan.json'),sha256=digest(OUT/'plan.json'),
                         preserved_count=len(nodes))),flush=True)


def run_session(plan,monitor):
    for production in (False,True):
        args=[plan['interpreter'],'-B',str(ENTRY),'--plan',str(OUT/'plan.json'),
              '--sha256',digest(OUT/'plan.json'),'--preflight-only']
        if production:args.append('--production')
        check=subprocess.run(args,capture_output=True,text=True,timeout=20.)
        save(OUT/('production_preflight.json' if production else 'probe_preflight.json'),
             dict(returncode=check.returncode,stdout=check.stdout,stderr=check.stderr))
        require(check.returncode==0,'camera preflight failed; original camera kept running')
    before=validate_control(plan,monitor)
    require(configuration_contract(monitor.master.getParam('/camera'))==plan['configuration_contract'],
            'camera configuration changed before stop')
    require(current_camera(monitor)==plan['old_camera'],'camera owner changed before stop')
    save(OUT/'before_stop.json',dict(camera=plan['old_camera'],state=before))
    stopped=False;error=None;restoration=None;known_uris={plan['old_camera_uri']}
    try:
        stopped=True
        stop_camera(plan['old_camera'])
        require_camera_absent(monitor,known_uris)
        launch(plan,False)
        ready=wait_ready(plan,monitor,'probe',known_uris)
        known_uris.add(ready['node_uri'])
        print(json.dumps(dict(probe_ready=True,pid=ready['new_camera']['pid'])),flush=True)
        deadline=time.monotonic()+35.
        summary=OUT/'probe/capture/summary.json'
        while not summary.exists() and time.monotonic()<deadline:
            validate_control(plan,monitor)
            require(owned_unit_camera('probe')==ready['new_camera'],'probe camera exited')
            time.sleep(.15)
        require(summary.exists(),'finite probe did not finish')
        # Allow the existing 2 Hz diagnostic parameter to include the last pair.
        time.sleep(.7)
        diagnostics=monitor.master.getParam('/camera_read_diagnostics')
        with monitor.lock:images=list(monitor.images)
        save(OUT/'probe/observed_publications.json',dict(images=images,read_diagnostics=diagnostics,
             state=validate_control(plan,monitor),summary_sha256=digest(summary)))
        result=json.loads(summary.read_text())
        counts=result['counts']
        require(result['error'] is None and
            all(counts[key]==10 for key in ('selected','completed','written')) and
            counts['queue_dropped']==0 and counts['interrupted_pairs']==0,
            'finite probe did not save all 10 complete pairs')
        for entry in result['files']:
            path=summary.parent/entry['name']
            require(path.stat().st_size==entry['bytes'] and digest(path)==entry['sha256'],
                    'saved capture file changed: '+entry['name'])
            if path.suffix=='.json':
                require(json.loads(path.read_text()).get('complete') is True,
                        'capture pair is incomplete: '+entry['name'])
    except BaseException as exc:
        error=repr(exc)
        save(OUT/'probe_failure.json',dict(error=error,recorded_ns=time.time_ns()))
    finally:
        if stopped:
            try:
                row=owned_unit_camera('probe')
                if row is not None and current_camera(monitor)==row:
                    known_uris.add(monitor.master.lookupNode('/supervisor_camera'))
                stop_probe_unit()
                deadline=time.monotonic()+12.
                while alive(plan['old_camera']) and time.monotonic()<deadline:time.sleep(.05)
                require(not alive(plan['old_camera']) and owned_unit_camera('probe') is None,
                        'existing SDK owner still alive')
                require_camera_absent(monitor,known_uris)
                validate_control(plan,monitor)
                launch(plan,True)
                restoration=wait_ready(plan,monitor,'restored')
                print(json.dumps(dict(production_restored=True,pid=restoration['new_camera']['pid'])),flush=True)
            except BaseException as exc:
                save(OUT/'restoration_failure.json',dict(error=repr(exc),recorded_ns=time.time_ns()))
                raise
    save(OUT/'result.json',dict(passed=error is None,probe_error=error,
        production_restored=restoration is not None,restoration=restoration,preserved=plan['preserved'],
        motion_commands_sent=False,mode_changes_sent=False,temperature_queried=False,
        preset_changed=False,control_epoch_preserved=True,scene_permission=False))
    require(error is None,'probe failed; production camera was restored: '+str(error))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('operation',choices=['prepare','run','inspect'])
    args=parser.parse_args()
    require(os.path.ismount('/media/zhuyupei/SanStand'),'SanStand unavailable')
    monitor=Monitor()
    try:
        if args.operation=='prepare':prepare(monitor);return
        plan=json.loads((OUT/'plan.json').read_text())
        for path,sha in plan['sources'].items():require(digest(path)==sha,'source changed: '+path)
        if args.operation=='inspect':
            print(json.dumps(dict(state=validate_control(plan,monitor),camera=current_camera(monitor)),ensure_ascii=False))
        else:run_session(plan,monitor)
    finally:monitor.close()


if __name__=='__main__':main()
