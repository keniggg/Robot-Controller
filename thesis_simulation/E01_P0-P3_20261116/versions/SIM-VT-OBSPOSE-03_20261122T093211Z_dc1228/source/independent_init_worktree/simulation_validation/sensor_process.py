"""Private sensor calculations in a separate interpreter; never world physics.

The existing one-exposure pipeline owns sampling and backpressure. Anonymous
pipes carry an immutable actual state and return the unchanged checked packet.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback
from types import SimpleNamespace

from .evidence import checked_path, plain, reference, write_new
from .graph_process import encode_packet, decode_packet
from .node_pipe import read_frame
from .direct_graph_pipe import DirectWriter, receive
from .render_wire_v2 import capture_budget_sec


def read_seal_progress(directory):
    from .sensor_finalization import read_record
    path=Path(directory)/'finalization_progress.json'
    if not path.exists():return None
    try:return read_record(path)
    except (OSError,ValueError) as exc:
        return dict(read_error=type(exc).__name__+': '+str(exc))


def validate_result(reply, request):
    if (reply.get('wire_sequence')!=request['index']
            or reply.get('index')!=request['index']):
        raise ValueError('sensor reply sequence mismatch')
    if reply.get('error'):
        raise RuntimeError('SENSOR_PROCESS_CHILD_ERROR: '+reply['error']['message'])
    if reply.get('identity')!=request['identity']:
        raise ValueError('sensor reply state/capture identity mismatch')
    latest=reply['latest'];identity=request['identity']
    if any(latest[k]!=identity[k] for k in ('frame_index','cycle','sequence','simulation_time_sec',
                                          'run_id','model_sha256')):
        raise ValueError('sensor reply exposure changed')


def block_steps(mj):
    blocked=[0]
    def forbidden(*a,**kw):
        blocked[0]+=1;raise RuntimeError('sensor replica cannot step physics')
    mj.mj_step=forbidden;mj.mj_step1=forbidden;mj.mj_step2=forbidden
    return blocked


def bound_fault(path=None):
    """Freeze the existing depth-only transform, with no scene/phase fields."""
    if path is None:
        return None, None
    from .sensor_fault import validate
    binding=reference(path)
    config=validate(json.loads(checked_path(binding).read_bytes()))
    return binding, SimpleNamespace(config=config)


def camera_options(configuration):
    options=dict(sample_hz=configuration['sample_hz'],
        record_sensor_stream=configuration['record_sensor_stream'],
        render_session=configuration['render_session'])
    binding=configuration.get('sensor_fault')
    if binding is not None:
        if options['record_sensor_stream'] is not True:
            raise ValueError('depth derivative requires original and derived recordings')
        from .sensor_fault import validate
        path=checked_path(binding)
        validate(json.loads(path.read_bytes()))
        options['sensor_fault']=path
    return options


def restore_snapshot(context, data, request, raw, count, epoch_ns):
    identity=request.get('identity');manifest=context['manifest']
    mj,np,model=context['mj'],context['np'],context['model']
    if (request.get('operation')!='capture' or request.get('index')!=count+1
            or request.get('wire_sequence')!=count+1
            or not isinstance(identity,dict) or identity.get('frame_index')!=count
            or any(identity.get(k)!=manifest[k] for k in ('run_id','model_sha256'))):
        raise ValueError('sensor request sequence/model mismatch')
    began=request.get('capture_monotonic_ns')
    if type(began) is not int or not 0<began<=time.monotonic_ns():
        raise ValueError('original capture clock required')
    if (len(raw)!=manifest['state_size']*8
            or hashlib.sha256(raw).hexdigest()!=identity['state_sha256']):
        raise ValueError('sensor state bytes mismatch')
    state=np.frombuffer(raw,dtype='<f8').copy()
    if not np.isfinite(state).all():raise ValueError('sensor state nonfinite')
    mj.mj_setState(model,data,state,context['spec'])
    restored=np.empty_like(state);mj.mj_getState(model,data,restored,context['spec'])
    if (restored.tobytes()!=raw or data.time!=identity['simulation_time_sec']
            or epoch_ns+round(float(data.time)*1e9)!=identity['stamp_ns']):
        raise ValueError('sensor restored state/capture time mismatch')
    return restored


class SensorProcess:
    def __init__(self, context, output, *, sample_hz, record_sensor_stream,
                 sensor_fault=None, render_session=None):
        if os.environ.get('INTEGRATED_SANDBOX')!='1' or not render_session:
            raise ValueError('isolated qualified remote sensor required')
        if not record_sensor_stream:
            raise ValueError('process sensor requires the recorded closure stream')
        fault_reference,fault=bound_fault(sensor_fault)
        self.render_session=self._load_render_session(render_session)
        self.c=context;self.output=Path(output);self.sample_hz=sample_hz
        self.epoch_ns=time.time_ns();self.remote_renderer=True;self.fault=fault
        self.packet=self.latest=None;self.count=0;self.failure=None;self.closed=False
        self.last_metrics=None;self.writer=None;self.in_rpc=False
        self.capture_wall_total_sec=0.;self.capture_wall_max_sec=0.;self.warm_capture_over_2s=0
        self.warm_capture_overrun_records=[]
        self.directory=self.output/'sensor_process';self.directory.mkdir()
        settings=dict(output=str(self.output),scene=str(context['scene']),
            manifest=plain(context['manifest']),spec=int(context['spec']),
            nominal_camera=plain(context.get('nominal_camera')),
            measured_camera=plain(context.get('measured_camera')),
            joint_names=[context['mj'].mj_id2name(context['model'],context['mj'].mjtObj.mjOBJ_JOINT,j)
                         for j in context['joints']],
            sample_hz=sample_hz,record_sensor_stream=True,render_session=str(render_session),
            epoch_ns=self.epoch_ns,worker_physical_steps=0)
        settings=self._settings(settings)
        if fault_reference is not None:
            settings['sensor_fault']=fault_reference
        path=self.directory/'configuration.json';write_new(path,settings)
        self.stderr=(self.directory/'stderr.log').open('xb')
        self.process=subprocess.Popen(self._command(path),stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=self.stderr,bufsize=0,close_fds=True,
            env=dict(os.environ,MUJOCO_GL='disable'))
        os.set_blocking(self.process.stdout.fileno(),False)

    def _load_render_session(self, path):
        from .render_channel import load_session
        return load_session(path)

    def _settings(self, settings):
        return settings

    def _command(self, path):
        return [sys.executable,'-B','-s','-m',__name__,str(path)]

    def update(self,data,cycle,sequence,force=False,capture_monotonic_ns=None):
        if self.closed or self.failure:raise RuntimeError('sensor process closed/failed; no retry')
        if not force:raise ValueError('process sensor receives explicit frozen exposures only')
        mj,np=self.c['mj'],self.c['np'];state=np.empty(self.c['manifest']['state_size'])
        mj.mj_getState(self.c['model'],data,state,self.c['spec']);raw=state.tobytes()
        began=capture_monotonic_ns
        if type(began) is not int or not 0<began<=time.monotonic_ns():
            raise ValueError('original capture clock required')
        identity=dict(frame_index=self.count,cycle=cycle,sequence=sequence,
            run_id=self.c['manifest']['run_id'],model_sha256=self.c['manifest']['model_sha256'],
            simulation_time_sec=float(data.time),stamp_ns=self.epoch_ns+round(float(data.time)*1e9),
            state_sha256=hashlib.sha256(raw).hexdigest())
        request=dict(operation='capture',index=self.count+1,identity=identity,
                     capture_monotonic_ns=began)
        deadline=began/1e9+capture_budget_sec(self.render_session,self.count)
        self.in_rpc=True
        try:
            if self.writer is None:self.writer=DirectWriter(self.process.stdin)
            self.writer.send(request,raw,deadline=deadline)
            reply,payload=receive(self.process.stdout.fileno(),deadline)
            validate_result(reply,request)
            packet=decode_packet(reply['packet'],payload)
            if packet is not None and (packet[1]['stamp_ns']!=identity['stamp_ns']
                    or any(packet[1][k]!=identity[k] for k in ('simulation_time_sec','sequence','run_id'))):
                raise ValueError('sensor process public packet restamped')
            completed=time.monotonic_ns()
            elapsed=(completed-began)/1e9
            if self.count>0 and elapsed>2.:
                if len(self.warm_capture_overrun_records)>=6000:
                    raise RuntimeError('bounded capture overrun evidence limit')
                self.warm_capture_overrun_records.append(dict(identity,
                    capture_monotonic_ns=began,completed_monotonic_ns=completed,
                    capture_wall_sec=elapsed,selected_budget_sec=capture_budget_sec(self.render_session,self.count),
                    accepted=completed/1e9<deadline,phase='parent_decode_completed'))
            if completed/1e9 >= deadline:
                raise TimeoutError('sensor decoded result after original capture deadline')
            elapsed=(completed-began)/1e9
            self.capture_wall_total_sec+=elapsed
            self.capture_wall_max_sec=max(self.capture_wall_max_sec,elapsed)
            self.warm_capture_over_2s+=int(self.count>0 and elapsed>2.)
            self.latest,self.packet=reply['latest'],packet
            self.last_metrics=reply['metrics'];self.count+=1
            return self.latest
        except BaseException as exc:
            self.failure=type(exc).__name__+': '+str(exc)
            raise
        finally:self.in_rpc=False

    def metrics(self):
        if self.in_rpc or self.last_metrics is None:
            raise RuntimeError('sensor metrics require a completed exposure')
        result=dict(self.last_metrics)
        result['sensor_process']=dict(pid=self.process.pid,frames=self.count,
            failure=self.failure,worker_physical_steps=0,physics_owner_gil_shared=False,
            sampling_owned_by_original_pipeline=True,
            capture_wall_total_sec=self.capture_wall_total_sec,
            capture_wall_max_sec=self.capture_wall_max_sec,
            warm_capture_over_original_2s=self.warm_capture_over_2s,
            capture_budget_origin='original exposure monotonic timestamp, no restart',
            transport_policy=self.render_session.get('transport_policy'),real_time_accepted=False)
        return result

    def export_packet(self):
        from .live_telemetry import CameraTelemetry
        return CameraTelemetry.export_packet(self)

    def close(self):
        if self.closed:return
        if self.in_rpc:raise RuntimeError('cannot close sensor while exposure is pending')
        self.closed=True;shutdown_error=None;seal=None;watchdog=None
        try:
            # EOF closes a fully drained serial stream; it grants no action.
            marker=self.output/'stepping_finished.json'
            if marker.exists():
                from .sensor_finalization import request_seal,observe
                seal=request_seal(self.output,self.c['manifest']['run_id'],self.process.pid,self.count)
            self.process.stdin.close()
            if seal is None:
                self.process.wait(timeout=15.)
            else:
                while self.process.poll() is None:
                    watchdog=observe(self.output,seal['run_id'],seal['owner_real_steps'],
                        watchdog=watchdog)
                    try:self.process.wait(timeout=.1)
                    except subprocess.TimeoutExpired:pass
                watchdog=observe(self.output,seal['run_id'],seal['owner_real_steps'],
                    watchdog=watchdog)
                if self.process.returncode==0:
                    from .sensor_finalization import completed_child_metrics,read_record
                    self.last_metrics=completed_child_metrics(
                        read_record(self.directory/'child_results.json'),
                        read_record(self.directory/'finalization_progress.json'),self.count)
        except BaseException as exc:
            shutdown_error=repr(exc)
            if self.process.poll() is None:self.process.kill();self.process.wait()
        finally:
            self.process.stdout.close();self.stderr.close()
            write_new(self.directory/'parent_results.json',dict(frames=self.count,
                failure=self.failure,returncode=self.process.returncode,
                shutdown_error=shutdown_error,physical_steps=0,
                warm_capture_overrun_records=getattr(self,'warm_capture_overrun_records',[]),
                capture_wall_total_sec=getattr(self,'capture_wall_total_sec',None),
                capture_wall_max_sec=getattr(self,'capture_wall_max_sec',None),
                warm_capture_over_original_2s=getattr(self,'warm_capture_over_2s',None),
                post_step_sealing_contract=seal,
                finalization_progress=(read_seal_progress(self.directory) if seal is not None else None)))
        if not self.failure and (shutdown_error or self.process.returncode):
            raise RuntimeError('sensor process did not close cleanly')


def child_main(configuration, *, camera_factory=None):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    from .a_dynamic_model import load_engine
    from .live_telemetry import CameraTelemetry
    cfg=json.loads(Path(configuration).read_bytes());output=Path(cfg['output'])
    directory=output/'sensor_process';scene=Path(cfg['scene']);manifest=cfg['manifest']
    inherited=sorted(os.sched_getaffinity(0));os.sched_setaffinity(0,inherited[-2:])
    mj,np,_=load_engine();model_path=scene/'model.xml'
    if reference(model_path)['sha256']!=manifest['model_sha256']:raise ValueError('sensor model changed')
    for name,h in manifest['files'].items():
        if name=='model.xml' or name.startswith('assets/'):
            if reference(scene/name)['sha256']!=h:raise ValueError('sensor asset changed')
    model=mj.MjModel.from_xml_path(str(model_path));data=mj.MjData(model)
    context=dict(mj=mj,np=np,model=model,scene=scene,manifest=manifest,spec=cfg['spec'],
        nominal_camera=cfg['nominal_camera'],measured_camera=cfg['measured_camera'],
        joints=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n) for n in cfg['joint_names']])
    blocked=block_steps(mj)
    writer=DirectWriter(sys.stdout.buffer);sys.stdout=sys.stderr
    camera=(camera_factory or CameraTelemetry)(context,output,**camera_options(cfg))
    if camera_factory is None:
        from .render_channel import load_session
        transport_session=load_session(cfg['render_session'])
    else:transport_session={}  # Explicit recorded-input factory, not a live render bypass.
    camera.epoch_ns=cfg['epoch_ns']
    if hasattr(camera.remote_renderer,'epoch_ns'):camera.remote_renderer.epoch_ns=cfg['epoch_ns']
    count=0;failure=None;began=time.monotonic_ns();cpu=time.process_time_ns()
    write_new(directory/'runtime.json',dict(pid=os.getpid(),cpus=sorted(os.sched_getaffinity(0)),
        network_namespace=os.readlink('/proc/self/ns/net'),physical_steps=0))
    try:
        while True:
            try:request,raw=read_frame(sys.stdin.buffer)
            except EOFError:break
            identity=request.get('identity');error=None;latest=packet=metrics=None;payload=b''
            try:
                restored=restore_snapshot(context,data,request,raw,count,cfg['epoch_ns'])
                latest=camera.update(data,identity['cycle'],identity['sequence'],force=True,
                    capture_monotonic_ns=request['capture_monotonic_ns'])
                mj.mj_getState(model,data,restored,cfg['spec'])
                if restored.tobytes()!=raw:raise ValueError('sensor changed frozen actual state')
                packet,payload=encode_packet(camera.packet);metrics=camera.metrics();count+=1
            except BaseException as exc:
                error=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
                failure=error
            reply=dict(index=request.get('index'),identity=identity,latest=latest,
                packet=packet,metrics=metrics,error=error)
            if 'transport_policy' in transport_session:
                capture_deadline=request['capture_monotonic_ns']/1e9+capture_budget_sec(
                    transport_session,identity['frame_index'])
                writer.send(reply,payload,deadline=capture_deadline)
            else:writer.send(reply,payload)
            if error:break
    except BaseException as exc:
        failure=failure or dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    finally:
        finalization_failure=None;seal_progress=None;final_metrics=None
        try:
            request=directory/'seal_request.json'
            if request.exists():
                from .sensor_finalization import binding,read_record,SealProgress,FIELDS
                expected=binding(output,manifest['run_id'],os.getpid())
                record=read_record(request)
                if (any(record.get(k)!=expected[k] for k in FIELDS)
                        or type(record.get('frames')) is not int or record['frames']!=count):
                    raise ValueError('sensor EOF did not drain the exact admitted captures')
                seal_progress=SealProgress(directory,expected)
                camera.remote_renderer.configure_finalization(seal_progress)
            camera.close()
        except BaseException as exc:
            finalization_failure=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
            if seal_progress is not None:
                try:seal_progress.fail(exc)
                except OSError:pass
        try:final_metrics=camera.metrics()
        except BaseException as exc:
            finalization_failure=finalization_failure or dict(type=type(exc).__name__,message=str(exc),phase='final_metrics')
        write_new(directory/'child_results.json',dict(frames=count,failure=failure,
            finalization_failure=finalization_failure,
            wall_sec=(time.monotonic_ns()-began)/1e9,cpu_sec=(time.process_time_ns()-cpu)/1e9,
            physical_steps=0,blocked_step_attempts=blocked[0],final_metrics=final_metrics))
    return 1 if failure or finalization_failure or blocked[0] else 0


if __name__=='__main__':
    raise SystemExit(child_main(sys.argv[1]))
