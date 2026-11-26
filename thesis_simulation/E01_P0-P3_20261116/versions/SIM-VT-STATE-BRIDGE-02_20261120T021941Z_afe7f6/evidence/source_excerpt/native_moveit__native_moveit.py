"""Pipe transport for real, isolated MoveIt algorithms; no ROS master or driver.

The core is not move_group's complete request-adapter pipeline. It runs its
installed KDL/FCL/OMPL/IPTP implementations and extra dense collision checks.
Only robot geometry and explicit sensor-derived planning scene inputs enter.
"""
import json
import os
from pathlib import Path
import re
import selectors
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

from .evidence import checked_path,reference,write_new
from .isolation import WORKSPACE
from .robot_planning_probe import URDF,URDF_SHA,SRDF
from .transport import SimulationShutdown,UnavailableBoundary

MODEL_STARTUP_TIMEOUT_SEC=45.


def decoded(value):
    if isinstance(value,dict):return {k:decoded(v) for k,v in value.items()}
    if isinstance(value,list):return [decoded(v) for v in value]
    if value=='true':return True
    if value=='false':return False
    if isinstance(value,str) and re.fullmatch(r'-?[0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?',value):
        return float(value) if any(c in value for c in '.eE') else int(value)
    return value


class NativeMoveIt:
    def __init__(self,build_result,parameter_record,output,seed):
        if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
        self.output=Path(output);self.output.mkdir();self.lock=threading.RLock();self.sequence=0
        self.parameters=json.loads(Path(parameter_record).read_bytes())['parameters']
        build=json.loads(Path(build_result).read_bytes());binary=checked_path(build['binary'])
        for key in ('source','native_parameters','vendor_sources','original_parameter_header',
                    'generated_parameter_header','generated_kdl_source','transport_seed_patch'):
            checked_path(build[key])
        if reference(URDF)['sha256']!=URDF_SHA:raise ValueError('A URDF identity changed')
        if self.parameters['/robot_description']!=URDF.read_text():raise ValueError('runtime robot description differs')
        root=ET.parse(URDF).getroot();assets={}
        for mesh in root.findall('.//mesh'):
            name=mesh.get('filename');prefix='package://alicia_d_descriptions/meshes/'
            if not name.startswith(prefix) or '/' in name[len(prefix):]:raise ValueError('unexpected mesh URI')
            source=WORKSPACE/'src/real-arm/alicia_d_descriptions/meshes'/name[len(prefix):]
            assets[source.name]=reference(source);mesh.set('filename','file://'+str(source))
        robot=self.output/'robot_only.urdf';robot.write_text(ET.tostring(root,encoding='unicode'))
        limits={}
        for name in ['Joint%d'%i for i in range(1,7)]+['right_finger']:
            limits[name]={key:self.parameters['/robot_description_planning/joint_limits/'+name+'/'+key]
                for key in ('has_velocity_limits','max_velocity','has_acceleration_limits','max_acceleration')}
        config=dict(seed=int(seed),parameters=self.parameters,joint_limits=limits,
            search_resolution=self.parameters['/robot_description_kinematics/alicia/kinematics_solver_search_resolution'],
            ik_timeout_sec=self.parameters['/robot_description_kinematics/alicia/kinematics_solver_timeout'])
        config_path=self.output/'native_configuration.json';write_new(config_path,config)
        self.stderr=(self.output/'native_stderr.log').open('x');self.stdout=(self.output/'native_stdout.log').open('xb')
        self.log=(self.output/'queries.jsonl').open('x',buffering=1)
        self.process=subprocess.Popen([str(binary),str(robot),str(SRDF),str(config_path)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr,bufsize=0,close_fds=True)
        self.selector=selectors.DefaultSelector();self.selector.register(self.process.stdout,selectors.EVENT_READ)
        self.buffer=b'';self.closed=False;self.stop_requested=threading.Event();self.terminal_failure=None
        write_new(self.output/'provenance.json',dict(schema=1,build=reference(build_result),
            parameters=reference(parameter_record),robot=reference(URDF),srdf=reference(SRDF),
            robot_uri_only_copy=reference(robot),assets=assets,seed=seed,hardware_connected=False,
            scope='native MoveIt KDL/FCL/CartesianInterpolator/IPTP and OMPL RRTConnect; not the full move_group request pipeline',
            parameter_transport='frozen local map; no ROS NodeHandle',state_transport='anonymous pipes only',
            collision_policy='original SRDF ACM, no overrides, additional 0.005rad dense path checks',
            aperture_contract='native right_finger is per-finger displacement 0..0.025m; public driver gap requires separate explicit conversion',
            object_truth_access=False))
        try:
            self.await_model_ready()
        except BaseException:
            self.close()
            raise

    def await_model_ready(self,timeout=MODEL_STARTUP_TIMEOUT_SEC):
        """A one-shot pre-sensor handshake, separate from the unchanged 8s query bound."""
        started=time.monotonic();deadline=started+timeout
        receipt=dict(schema=1,scope='model/FCL initialization only; no motion or planning authority',
            initialized_before_live_sensor_graph=True,model_startup_timeout_sec=timeout,
            original_pipe_timeout_sec=8.,hardware_connected=False,
            process_before=self.process_observation())
        try:
            while True:
                self.check_running()
                while b'\n' in self.buffer:
                    line,self.buffer=self.buffer.split(b'\n',1);self.stdout.write(line+b'\n')
                    if line.startswith(b'SIM_READY '):
                        ready=decoded(json.loads(line[len(b'SIM_READY '):]))
                        neutral=ready.get('neutral_fcl',{})
                        if (ready.get('schema')!=1 or ready.get('phase')!='model_ready'
                                or ready.get('hardware_connected') is not False or ready.get('ros_connections')!=0
                                or neutral.get('schema')!=1 or type(neutral.get('valid')) is not bool
                                or neutral.get('hardware_connected') is not False or neutral.get('ros_connections')!=0):
                            raise RuntimeError('native model readiness response invalid')
                        receipt.update(status='MODEL_READY',response=ready)
                        return ready
                    if line.startswith(b'SIM_'):raise RuntimeError('native result before readiness')
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError('native model initialization deadline')
                if not self.selector.select(min(.1,remaining)):
                    if self.process.poll() is not None:raise RuntimeError('native backend exited during initialization')
                    continue
                block=os.read(self.process.stdout.fileno(),65536)
                if not block:raise RuntimeError('native backend EOF during initialization')
                self.buffer+=block
                if len(self.buffer)>16000000:raise RuntimeError('native readiness response too large')
        except BaseException as exc:
            receipt.update(status='MODEL_STARTUP_FAILED',error=repr(exc))
            self.terminal_failure=dict(sequence=0,operation='model_initialization',error=repr(exc),
                returncode=self.process.poll())
            if self.process.poll() is None:self.process.kill()
            raise
        finally:
            receipt.update(wall_sec=time.monotonic()-started,process_after=self.process_observation())
            write_new(self.output/'startup_readiness.json',receipt)

    def process_observation(self):
        """Read only this isolated subprocess's own CPU and residency counters."""
        try:
            fields=Path('/proc/%d/stat'%self.process.pid).read_text().rsplit(')',1)[1].split()
            hz=os.sysconf('SC_CLK_TCK')
            return dict(state=fields[0],user_cpu_sec=int(fields[11])/hz,
                system_cpu_sec=int(fields[12])/hz,rss_bytes=int(fields[21])*os.sysconf('SC_PAGE_SIZE'))
        except (OSError,ValueError,IndexError):return None

    def query(self,request,timeout=8.):
        with self.lock:
            self.check_running()
            if self.closed:raise RuntimeError('native backend closed')
            self.sequence+=1;start=time.perf_counter();deadline=time.monotonic()+timeout
            row=dict(sequence=self.sequence,request=request,started_monotonic_ns=time.monotonic_ns(),
                     process_before=self.process_observation())
            try:
                raw=(json.dumps(request,allow_nan=False,separators=(',',':'))+'\n').encode()
                sent=self.process.stdin.write(raw)
                if sent!=len(raw):raise BrokenPipeError('partial native request write')
                while True:
                    self.check_running()
                    while b'\n' in self.buffer:
                        line,self.buffer=self.buffer.split(b'\n',1);self.stdout.write(line+b'\n')
                        if line.startswith(b'SIM_RESULT '):
                            result=decoded(json.loads(line[len(b'SIM_RESULT '):]));row['result']=result
                            if 'error' in result:raise RuntimeError('native backend: '+result['error'])
                            return result
                    remaining=deadline-time.monotonic()
                    if remaining<=0:raise TimeoutError('native planning response deadline')
                    if not self.selector.select(min(.1,remaining)):
                        if self.process.poll() is not None:raise RuntimeError('native backend exited '+str(self.process.returncode))
                        continue
                    block=os.read(self.process.stdout.fileno(),65536)
                    if not block:raise RuntimeError('native backend EOF')
                    self.buffer+=block
                    if len(self.buffer)>16000000:raise RuntimeError('native response too large')
            except BaseException as exc:
                row['error']=repr(exc)
                fatal=(isinstance(exc,(TimeoutError,BrokenPipeError,json.JSONDecodeError,UnicodeDecodeError))
                       or self.process.poll() is not None
                       or str(exc) in ('native backend EOF','native response too large'))
                if fatal:
                    self.terminal_failure=dict(sequence=self.sequence,error=repr(exc),
                        operation=request.get('operation'),returncode=self.process.poll())
                    if self.process.poll() is None:self.process.kill()
                raise
            finally:
                row['process_after']=self.process_observation()
                row['transport_wall_sec']=time.perf_counter()-start;self.log.write(json.dumps(row,ensure_ascii=False)+'\n')

    def request_stop(self):
        self.stop_requested.set()

    def check_running(self):
        if self.stop_requested.is_set():
            raise SimulationShutdown('native planning cancelled by experiment stop')
        if getattr(self,'terminal_failure',None):
            raise UnavailableBoundary('NATIVE_PLANNING_TRANSPORT_FAILED: '+str(self.terminal_failure))

    def close(self):
        self.request_stop()
        if not self.lock.acquire(timeout=2.):
            raise TimeoutError('native query did not yield to explicit shutdown')
        try:
            if self.closed:return
            self.closed=True
            self.process.stdin.close()
            try:self.process.wait(timeout=3.)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
            self.selector.close();self.stderr.close();self.stdout.close();self.log.close()
            write_new(self.output/'process_result.json',dict(returncode=self.process.returncode,queries=self.sequence,
                terminal_failure=getattr(self,'terminal_failure',None),
                explicit_stop_requested=True,hardware_connected=False,source=reference(__file__)))
        finally:self.lock.release()
