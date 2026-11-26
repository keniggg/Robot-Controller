"""Two explicitly planned phases of original physics; never retry on failure."""
import argparse
import json
import os
from pathlib import Path
import time
import uuid

from .evidence import reference, write_new
from .visual_capture import prepare_context


def atomic_json(path, value):
    raw=json.dumps(value,separators=(',',':'),allow_nan=False).encode()
    temporary=path.with_name(path.name+'.next')
    with temporary.open('wb') as stream:
        stream.write(raw);stream.flush()
    temporary.replace(path)


class Recorder:
    def __init__(self, context, paced):
        self.c=context;self.paced=paced;self.sequence=0;self.cycle=0
        self.phase='starting';self.frames=[];self.last_record=None;self.last_published_step=-1
        self.events=(context['output']/'events.worker.jsonl').open('a',buffering=1)
        self.trace=(context['output']/'trajectory.jsonl').open('a',buffering=1)
        self.executions=[];self.total_barrier_wait_ns=0

    def event(self, event, **fields):
        self.events.write(json.dumps(dict(schema=1,run_id=self.c['capture_id'],
            event=event,monotonic_ns=time.monotonic_ns(),utc_ns=time.time_ns(),
            cycle=self.cycle,origin='physics_worker',**fields),allow_nan=False)+'\n')

    def begin(self, cycle):
        self.cycle=cycle;self.phase='backend_setup';self.role='reference_capture' if cycle==0 else 'measurement'
        self.step_ns=[];self.simulated_ns=0;self.observer_ns=0;self.state_capture_ns=0
        self.serialization_ns=0;self.publication_io_ns=0;self.intentional_wait_ns=0
        self.controller_ns=0;self.controller_calls={};self.controller_depth=0
        self.next_frame=0.;self.wall_origin=None;self.last_record=None;self.last_published_step=-1
        self.event('execution_started',execution_role=self.role)

    def set_phase(self, name):
        self.phase=name;self.event('phase_entered',phase=name)

    def publish(self, record, force=False):
        if not force and record['simulation_time_sec']+1e-12<self.next_frame:return
        if record['step']==self.last_published_step:return
        self.next_frame=record['simulation_time_sec']+1./30.
        if self.paced:
            if self.wall_origin is None:self.wall_origin=time.monotonic()-record['simulation_time_sec']
            delay=self.wall_origin+record['simulation_time_sec']-time.monotonic()
            if delay>0:
                began=time.perf_counter_ns();time.sleep(delay);self.intentional_wait_ns+=time.perf_counter_ns()-began
        began=time.perf_counter_ns()
        frame={key:record[key] for key in ('schema','run_id','model_sha256','cycle','phase',
            'simulation_time_sec','producer_monotonic_ns','source_snapshot_stamp_sec',
            'state','step','contact_count','execution_role')}
        frame.update(sequence=self.sequence,mode='live_mj_step',end_to_end_grasp_success=False)
        self.sequence+=1;self.last_published_step=record['step']
        if self.cycle==0:self.frames.append(frame)
        raw=json.dumps(frame,separators=(',',':'),allow_nan=False)
        self.serialization_ns+=time.perf_counter_ns()-began
        began=time.perf_counter_ns();path=self.c['output']/'latest.json'
        temporary=path.with_name('latest.next.json');temporary.write_text(raw);temporary.replace(path)
        self.publication_io_ns+=time.perf_counter_ns()-began

    def step(self, model, data, *args, **kwargs):
        mj=self.c['mujoco'];np=self.c['np'];before_time=float(data.time)
        start=time.perf_counter_ns();mj.mj_step(model,data,*args,**kwargs);cost=time.perf_counter_ns()-start
        self.step_ns.append(cost);self.simulated_ns+=round((float(data.time)-before_time)*1e9)
        observed=time.perf_counter_ns();capture=time.perf_counter_ns()
        values=np.empty(self.c['state_size']);mj.mj_getState(model,data,values,self.c['spec'])
        if not np.isfinite(values).all():raise ValueError('nonfinite physical state')
        self.state_capture_ns+=time.perf_counter_ns()-capture
        serial=time.perf_counter_ns()
        record=dict(schema=1,run_id=self.c['capture_id'],model_sha256=self.c['manifest']['model_sha256'],
            cycle=self.cycle,execution_role=self.role,phase=self.phase,step=len(self.step_ns),
            simulation_time_sec=float(data.time),producer_monotonic_ns=time.monotonic_ns(),
            source_snapshot_stamp_sec=self.c['payload']['snapshot_stamp_sec'],state=values.tolist(),
            contact_count=int(data.ncon),mj_step_wall_ns=cost)
        raw=json.dumps(record,separators=(',',':'),allow_nan=False)+'\n'
        self.serialization_ns+=time.perf_counter_ns()-serial
        io_start=time.perf_counter_ns();self.trace.write(raw);self.publication_io_ns+=time.perf_counter_ns()-io_start
        self.last_record=record;self.publish(record)
        self.observer_ns+=time.perf_counter_ns()-observed

    def finish(self, response, backend_wall_ns, cpu_ns):
        np=self.c['np'];pure=sum(self.step_ns)
        backend_other=backend_wall_ns-pure-self.observer_ns-self.controller_ns
        observer_other=self.observer_ns-self.state_capture_ns-self.serialization_ns-self.publication_io_ns-self.intentional_wait_ns
        if min(backend_other,observer_other)<0:raise RuntimeError('overlapping timing scopes')
        metrics=dict(real_mj_step_calls=len(self.step_ns),simulated_sec=self.simulated_ns/1e9,
            mj_step_wall_sec=pure/1e9,mj_step_p50_us=float(np.percentile(self.step_ns,50))/1000. if self.step_ns else None,
            mj_step_p95_us=float(np.percentile(self.step_ns,95))/1000. if self.step_ns else None,
            physics_only_rtf=self.simulated_ns/pure if pure else None,
            backend_wall_sec=backend_wall_ns/1e9,backend_cpu_sec=cpu_ns/1e9,
            controller_update_wall_sec=self.controller_ns/1e9,controller_calls=self.controller_calls,
            backend_other_wall_sec=backend_other/1e9,state_capture_wall_sec=self.state_capture_ns/1e9,
            serialization_wall_sec=self.serialization_ns/1e9,publication_io_wall_sec=self.publication_io_ns/1e9,
            intentional_pacing_wait_sec=self.intentional_wait_ns/1e9,observer_other_wall_sec=observer_other/1e9)
        # The terminal frame is another observation of the last actual step,
        # not an invented step. Its observer overhead is outside backend timing.
        terminal=time.perf_counter_ns()
        if self.last_record is not None:self.publish(self.last_record,force=True)
        metrics['terminal_observation_wall_sec']=(time.perf_counter_ns()-terminal)/1e9
        result=dict(cycle=self.cycle,execution_role=self.role,metrics=metrics,physics_result=response)
        self.executions.append(result)
        write_new(self.c['output']/('execution_%02d.json'%self.cycle),result)
        if (self.c['output']/'latest.json').exists():
            state=json.loads((self.c['output']/'latest.json').read_text())
            state.update(phase='finished',mode='finished_mj_step',result=response)
            atomic_json(self.c['output']/'latest.json',state)
        self.event('execution_completed',execution_role=self.role,
            simulation_ok=response['simulation_ok'],lift_success=response['lift_success'],
            failure_code=response.get('failure_code'),metrics=metrics)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',type=int,choices=(0,1,2),required=True)
    parser.add_argument('--run-id',required=True)
    parser.add_argument('--measurements',type=int,default=1)
    parser.add_argument('--pace',action='store_true')
    args=parser.parse_args()
    if not 1<=args.measurements<=5:raise ValueError('one to five predefined measurements required')
    if not args.run_id.startswith('mujoco-') or uuid.UUID(args.run_id[7:]).hex!=args.run_id[7:]:raise ValueError('invalid run identity')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);setup=time.perf_counter_ns()
    c=prepare_context(output,args.case,args.run_id);rec=Recorder(c,args.pace)
    setup_ns=time.perf_counter_ns()-setup
    class Observed:
        def __getattr__(self,name):return getattr(c['mujoco'],name)
        def mj_step(self,*a,**kw):return rec.step(*a,**kw)
    backend=c['backend'];backend._mujoco=Observed()
    for name,phase in (('_simulate_close_contact','support_prepare_and_close'),('_simulate_lift','lift_contact_check')):
        original=getattr(backend,name)
        def phase_call(*a,_original=original,_phase=phase,**kw):
            rec.set_phase(_phase);return _original(*a,**kw)
        setattr(backend,name,phase_call)
    for name in ('_set_arm_qpos','_command_arm_joint_positions','_apply_velocity_consistent_arm_reference'):
        original=getattr(backend,name)
        def controller_call(*a,_original=original,_name=name,**kw):
            outer=rec.controller_depth==0;began=time.perf_counter_ns();rec.controller_depth+=1
            rec.controller_calls[_name]=rec.controller_calls.get(_name,0)+1
            try:return _original(*a,**kw)
            finally:
                rec.controller_depth-=1
                if outer:rec.controller_ns+=time.perf_counter_ns()-began
        setattr(backend,name,controller_call)
    rec.event('round_worker_started',reference_executions=1,measurement_executions=args.measurements,
        setup_wall_sec=setup_ns/1e9,original_source_snapshot_stamp_sec=c['payload']['snapshot_stamp_sec'])
    try:
        for cycle in range(1+args.measurements):
            if (output/'display_stop.json').exists():break
            rec.begin(cycle);began=time.perf_counter_ns();cpu=time.process_time_ns()
            response=backend._simulate_validated_grasp(c['validated'],c['payload']['plan_id'])
            backend_ns=time.perf_counter_ns()-began;cpu_ns=time.process_time_ns()-cpu
            response=c['engine']._normalize_http_simulation_result(c['validated'],response,backend)
            write_new(output/('original_response_%02d.json'%cycle),response)
            if c['payload']!=c['before']:raise ValueError('original historical request mutated')
            rec.finish(response,backend_ns,cpu_ns)
            if cycle==0:
                if not rec.frames:
                    rec.event('reference_ended_before_any_physical_state');break
                write_new(c['bundle']/'frames.json',rec.frames)
                c['manifest']['files']['frames.json']=reference(c['bundle']/'frames.json')['sha256']
                c['manifest'].update(recorded_frames_scope='actual reference execution, cycle 0',
                    planned_measurement_executions=args.measurements)
                write_new(c['bundle']/'manifest.json',c['manifest'])
                state=json.loads((output/'latest.json').read_text());state['mode']='between_live_cycles'
                atomic_json(output/'latest.json',state)
                write_new(output/'publication_ready.json',dict(schema=1,run_id=args.run_id,manifest=reference(c['bundle']/'manifest.json')))
                rec.event('reference_sealed_waiting_publication')
                wait=time.perf_counter_ns();deadline=time.monotonic()+60.
                while not (output/'measurement_release.json').exists():
                    if (output/'display_stop.json').exists():break
                    if time.monotonic()>deadline:raise TimeoutError('publication barrier timed out')
                    time.sleep(.02)
                rec.total_barrier_wait_ns+=time.perf_counter_ns()-wait
                if (output/'measurement_release.json').exists():
                    release=json.loads((output/'measurement_release.json').read_text())
                    if release.get('run_id')!=args.run_id:raise ValueError('measurement release identity mismatch')
                rec.event('publication_barrier_ended',intentional_wait_sec=rec.total_barrier_wait_ns/1e9)
        write_new(output/'worker_results.json',dict(schema=1,run_id=args.run_id,
            executions=rec.executions,setup_wall_sec=setup_ns/1e9,
            publication_barrier_wait_sec=rec.total_barrier_wait_ns/1e9,
            operator_stopped=(output/'display_stop.json').exists(),
            planned_measurements=args.measurements,full_task_end_to_end=False,hardware_connected=False))
    except BaseException as exc:
        rec.event('worker_error',error_type=type(exc).__name__,message=str(exc));raise
    finally:
        if (output/'latest.json').exists():
            state=json.loads((output/'latest.json').read_text());state.update(mode='finished_mj_step',phase='finished')
            atomic_json(output/'latest.json',state)
        rec.trace.close();rec.events.close()


if __name__=='__main__':main()
