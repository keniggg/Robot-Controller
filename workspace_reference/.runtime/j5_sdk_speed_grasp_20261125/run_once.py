
import subprocess
import base64
import hashlib
import importlib.util
import json
import os
import sys
import threading
import time
import types
import urllib.request
import xmlrpc.client
from pathlib import Path

W=Path.cwd()
deployment = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye30_20261124t114925090095z')
receipt = json.loads((deployment / 'DEPLOYMENT_COMPLETED.json').read_text())
runtime_inventory = json.loads(Path(os.environ['GRASP_RESTART_BINDING']).read_text())
expected_nodes = runtime_inventory['nodes']
record=Path(os.environ['GRASP_RECORD_DIR'])
sys.path.insert(0,str(W/'tools'))
import run_recorded_manual_grasp as original
import grasp_attempt_boundary as boundary
import finish_returned_grasp as finish
from alicia_grasp_modes.selection import parse_selection
from alicia_grasp_modes.srv import SetGraspMode
from alicia_flexible_grasp.robot.actuation_bootstrap import PENDING_BOOTSTRAP_STATES

def load(path,name):
    spec=importlib.util.spec_from_file_location(name,path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

health=load(W/'.runtime/verify_active_remote_readiness_20261020.py','gen36_health')

GUI='/alicia_supervisor_gui'
DRIVER='/alicia_d_driver_node'
OWNERS=dict(joint=DRIVER,epoch=DRIVER,manual=GUI,task='/grasp_task_node',
    mode='/grasp_mode_router',arm='/bessica_d_hw_interface',hand='/bessica_d_hw_interface',
    actuation=DRIVER,ready=DRIVER,enabled=DRIVER)
def require(ok,msg):
    if not ok:
        raise RuntimeError(msg)

def wait_selection_commit(rospy, prior, timeout_sec=original.SELECTION_TIMEOUT_SEC):
    """Require the router's own completed selection and status transaction."""
    from std_msgs.msg import String
    from alicia_grasp_modes.selection import parse_selection
    lock, received, subscriptions = threading.Lock(), {}, []
    deadline = time.monotonic()+timeout_sec
    def receive(name, message):
        if (message._connection_header.get('callerid') != '/grasp_mode_router'
                or message._connection_header.get('latching') != '1'):
            return
        try:
            payload = json.loads(message.data); selected = parse_selection(payload)
        except (TypeError, ValueError):
            return
        with lock: received[name] = (selected,payload)
    selected = None
    try:
        for name in ('selection','status'):
            subscriptions.append(rospy.Subscriber('/grasp_mode/'+name,String,
                lambda msg,key=name:receive(key,msg),queue_size=2))
        while time.monotonic() < deadline and not rospy.is_shutdown():
            candidate = parse_selection(rospy.get_param('/grasp_mode/selection'))
            if candidate != prior:
                require(candidate['generation'] == prior['generation']+1 and candidate['stamp_ns'] > prior['stamp_ns']
                        and candidate['mode'] == 'unknown' and candidate['strategy'] == 'observe_return',
                        'selection is not the exact requested successor')
                require(selected is None or selected == candidate, 'selection changed during commit acknowledgement')
                selected = candidate
            else:
                require(selected is None, 'selection reverted during commit acknowledgement')
            with lock: committed,status = received.get('selection'),received.get('status')
            if selected is not None and status is not None and status[0] == selected:
                require(status[1].get('state') != 'error', 'selection reset failed: '+str(status[1].get('detail','')))
                if committed is not None and committed[0] == selected and status[1].get('state') in ('waiting_for_target','ready'):
                    require(parse_selection(rospy.get_param('/grasp_mode/selection')) == selected,
                            'selection changed before runner release')
                    require(time.monotonic() < deadline and not rospy.is_shutdown(), 'selection commit expired')
                    return selected,dict(status[1])
            time.sleep(.025)
        raise RuntimeError('router-own selection commit acknowledgement missing; no retry')
    finally:
        for sub in subscriptions: sub.unregister()

class Attempt(original.Session):
    def __init__(self):
        self.ctx=types.SimpleNamespace(idle=types.SimpleNamespace(GUI=GUI,OWNERS=OWNERS))
        self.record=record
        self.lock,self.states,self.samples=threading.RLock(),{},[]
        self.subscriptions,self.publisher,self.prepared=[],None,None
        self.selected=None
        self.automatic_requested=False
        self.was_released=False
        self.node_ids=None
        self.report={'kind':'current_assembly_pair_single_grasp_attempt','instruction_source':'actual_user_message',
          'instruction_text':runtime_inventory['current_instruction'],'deployed_pair_receipt':str(deployment / 'DEPLOYMENT_COMPLETED.json'),
          'pair_sha256':receipt['pair_sha256'],
          'started_ns':time.time_ns(),'automatic_retry':False,'disable_command_sent':False}
        self.save()

    def save(self):
        path=self.record/'current_pair_attempt.json'
        tmp=self.record/'current_pair_attempt.pending.json'
        tmp.write_text(json.dumps(self.report,ensure_ascii=False,indent=2)+'\n')
        os.replace(tmp,path)

    def binding(self):
        pubs,subs,servers=map(dict,self.master.getSystemState())
        for key,topic,_ in self.topics:
            owners=[OWNERS[key]]
            if key=='manual' and self.publisher is not None:
                owners.append(self.rospy.get_name())
            require(sorted(pubs.get(topic,[]))==sorted(owners),'current topic ownership differs: '+topic)
        for name,owner in {'/grasp/start':'/grasp_mode_router','/grasp_mode/select':'/grasp_mode_router',
            '/grasp_6d/request_plan':'/remote_grasp6d_node','/grasp/current_plan':'/grasp_task_node'}.items():
            require(servers.get(name)==[owner],'current service ownership differs: '+name)
        expected = {name: expected_nodes[name]['pid'] for name in (
            DRIVER, '/bessica_d_hw_interface', '/grasp_task_node', '/grasp_mode_router',
            GUI, '/remote_grasp6d_node', '/handeye_transform', '/robot_state_publisher',
            '/move_group', '/motion_gateway', '/supervisor_camera', '/unknown_tabletop_perception')}
        model = self.rospy.get_param('/robot_description')
        calibration_path = Path(self.rospy.get_param('/handeye/calibration_file'))
        require(hashlib.sha256(model.encode()).hexdigest() == receipt['model_sha256'], 'active URDF differs from approved pair')
        require(hashlib.sha256(calibration_path.read_bytes()).hexdigest() == receipt['handeye_sha256'], 'active hand-eye file differs from approved pair')
        current={}
        for name,pid in expected.items():
            uri=self.master.lookupNode(name)
            code,msg,live=xmlrpc.client.ServerProxy(uri).getPid(self.rospy.get_name())
            require(code==1 and live==pid,'ROS process changed since direct startup: '+name)
            current[name]=[pid,uri]
        require(self.node_ids is None or current==self.node_ids,'ROS owner identity changed')
        self.node_ids=current
        require(self.rospy.get_param('/alicia_d_driver_node/software_temperature_monitoring_enabled') is False
                and self.rospy.get_param('/alicia_d_driver_node/temperature_poll_rate_hz')==0.,
               'original driver monitoring configuration differs')
        return current

    def observe(self,manual_return=False,timeout_sec=5.):
        nodes=self.binding()
        policy={k:self.rospy.get_param(k) for k in ('/grasp/require_actuation_confirmation',
               '/grasp/auto_confirm_actuation_from_observation','/grasp/use_grasp6d_plan',
               '/grasp/actuation_confirmation_freshness_sec')}
        deadline=time.monotonic()+timeout_sec
        last='SDK sample window incomplete'
        while time.monotonic()<deadline and not self.rospy.is_shutdown():
            with self.lock:
                ready=len(self.samples)>=20
            if not ready:
                time.sleep(.025)
                continue
            try:
                for key,topic,kind in self.topics:
                    if key not in ('joint','arm','hand'):
                        require(time.monotonic()<deadline,'snapshot deadline reached')
                        self.receive(key,self.rospy.wait_for_message(topic,kind,timeout=min(1.,max(.05,deadline-time.monotonic()))))
                with self.lock:
                    samples,states=list(self.samples[-20:]),dict(self.states)
                epoch=states['epoch'][0].stamp.to_nsec()
                now=self.rospy.Time.now().to_nsec()
                if manual_return:
                    evidence=boundary.validate_manual_return_snapshot(samples,states,now,epoch,OWNERS)
                else:
                    evidence=original.validate_automatic_entry_snapshot(samples,states,now,epoch,OWNERS,policy,boundary)
                    require(evidence['actuation_confirmed'],'this attempt awaits confirmed measured actuation')
                parameter=self.rospy.get_param('/gui/joint_direct_mode')
                require(type(parameter) is bool and states['manual'][0].data is parameter,'GUI acknowledgement differs')
                selection=parse_selection(self.rospy.get_param('/grasp_mode/selection'))
                require(self.selected is None or self.selected==selection,'attempt selection changed')
                return dict(manual_parameter=parameter,gui_manual_ack=states['manual'][0].data,
                   epoch_ns=epoch,selection=selection,policy=policy,node_identities=nodes,
                   latest_sdk_stamp_ns=samples[-1]['stamp_ns'],telemetry=evidence)
            except Exception as exc:
                last=str(exc)
                time.sleep(.025)
        raise RuntimeError('current observation unavailable: '+last)

    def dependency(self):
        binding = {'master_uri': os.environ.get('ROS_MASTER_URI', 'http://localhost:11311'),
                   'node_name': '/remote_grasp6d_node'}
        observed = health.observe(binding)
        deployment_inventory = runtime_inventory
        expected_url = deployment_inventory['parameters'][health.URL]
        require(observed['node_identity']['pid'] == expected_nodes['/remote_grasp6d_node']['pid']
                and observed['parameters'][health.URL] == expected_url,
                'prediction endpoint or consumer changed since paired startup')
        url = health.valid_url(expected_url)
        result = health.fetch(url + '/health', observed['proxy_environment'])
        encoded = result.pop('body_base64', None)
        self.report['health_probe'] = result
        require(result.get('http_status') == 200 and result.get('body_complete') is True
                and result.get('response_url') == url + '/health' and bool(encoded),
                'prediction /health did not return a complete 200')
        client = W / 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/remote_grasp6d_client.py'
        contract = health.client_contract({'path': str(client), 'sha256': hashlib.sha256(client.read_bytes()).hexdigest()})
        payload = health.strict_json(base64.b64decode(encoded, validate=True))
        self.report['health_verified'] = health.validate_health(payload, {
            '_client_contract': contract, 'allowed_backends': ['graspnet_baseline'],
            'parameters': observed['parameters']})
        require(health.observe(binding) == observed, 'prediction process drift during health check')
        simulation_url = self.rospy.get_param('/mujoco_digital_twin/server_url')
        require(simulation_url == 'http://127.0.0.1:8004', 'approved simulation binding changed')
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(simulation_url + '/health', timeout=3) as response:
            simulation = json.load(response)['digital_twin']
        require(simulation['ok'] is True and simulation['candidate_pair_sha256'] == receipt['pair_sha256']
                and simulation['compiled_gripper_contract_passed'] is True, 'MuJoCo pair binding unavailable')
        self.report['simulation_health'] = simulation
        print('CURRENT_PAIR_DEPENDENCIES_READY remote=%s simulation=%s' % (url, simulation_url), flush=True)
        return time.monotonic()

    def verify_speed(self):
        speed = runtime_inventory['speed']
        measured = self.rospy.get_param(speed['parameter'])
        require(type(measured) is float and measured == speed['value_rad_s'],
                'lower speed binding changed before motion')
        sdk_speed = speed['sdk_speed_parameter']
        require(self.rospy.get_param(sdk_speed) == speed['sdk_speed_deg_s'],
                'reviewed SDK speed changed before motion')
        self.report['speed'] = speed

    def run_once(self):
        self.connect()
        trace.start(self.rospy)
        self.verify_speed()
        healthy_at=self.dependency()
        require(self.rospy.get_param('/camera/simulate') is False and
                self.rospy.get_param('/camera/fallback_to_simulation') is False,'real RGB-D configuration required')
        self.prepare_publisher()
        before=self.observe()
        require(time.monotonic()-healthy_at < 30.,'WSL readiness expired')
        self.report['before']=before
        require(before['selection']['mode'] == 'unknown' and before['selection']['strategy'] == 'observe_return',
                'current task strategy differs from approved automatic routing')
        self.automatic_requested=True
        if before['manual_parameter'] is True:
            request=self.request_mode(False,before)
            self.wait_ack(False,request)
            self.report['automatic_ack_ns']=request
        else:
            require(before['gui_manual_ack'] is False,'operator automatic handoff unacknowledged by the current GUI')
            self.report['operator_already_in_automatic_with_own_ack']=True
        self.save()
        print('CURRENT_PAIR_AUTOMATIC_GUI_ACK',flush=True)
        response=self.rospy.ServiceProxy('/grasp_mode/select',SetGraspMode)('unknown','observe_return')
        require(response.success,response.message)
        self.selected,ack=wait_selection_commit(self.rospy,before['selection'])
        self.report['selection']=self.selected
        self.report['selection_ack']=ack
        self.save()
        print('CURRENT_PAIR_SELECTION',json.dumps(self.selected),flush=True)
        command=[sys.executable,'-B','-u',str(W/'src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py'),
                 '--mode','unknown','--strategy','observe_return','--expected-selection-json',json.dumps(self.selected)]
        self.binding()
        self.report['command']=command
        self.save()
        self.verify_speed()
        self.runner_process=subprocess.Popen(command)
        self.was_released=True
        return self.runner_process.wait()

    def restore(self):
        if not self.automatic_requested:
            return {'manual_request_sent':False,'outcome':'automatic_not_requested'}
        a=self
        class Adapter:
            def verify_closed(self):
                require(not a.was_released or a.runner_process.poll() is not None,'grasp runner is still active')
                last=(record/'runner.log').read_text(errors='replace')
                require('execution_response_unknown=True' not in last,'execution ownership remains unresolved')
            def recheck(self): a.binding()
            def observe_idle(self): return a.observe(manual_return=True,timeout_sec=7.)
            def prepare_manual_request(self): a.prepare_publisher()
            def request_manual(self,value): return a.request_mode(True,value)
            def wait_gui_own_ack(self,stamp): a.wait_ack(True,stamp)
        return finish.finish_returned_attempt(Adapter())

from trace_quiesce_readonly import MotionTrace

trace = MotionTrace(record)
attempt=Attempt()
code=1
try:
    code=attempt.run_once()
    attempt.report['runner_returncode']=code
except Exception as exc:
    attempt.report['launcher_error']=repr(exc)
    print('CURRENT_PAIR_ATTEMPT_ERROR',repr(exc),flush=True)
finally:
    try:
        attempt.report['manual_return']=attempt.restore()
    except Exception as exc:
        attempt.report['manual_return_error']=repr(exc)
        print('CURRENT_PAIR_MANUAL_RETURN_HELD',repr(exc),flush=True)
        if code==0:
            code=1
    attempt.report['finished_ns']=time.time_ns()
    attempt.save()
    try:
        trace.close()
    finally:
        attempt.close()
sys.exit(code)

