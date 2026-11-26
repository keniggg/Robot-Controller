"""Sample synchronously on one process and keep original FCL rows and frame of origin."""
import copy,json,os,sys,time
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'controller_integration'))
from frozen import PREP
from bench_clearance import BenchClearance
from measurement_geometry import ModelGeometry
from measurement import Recorder
from stop_owner import AXES
class NativeJournal:
    def __init__(self,mj,model,ids,directory):
        self.ids=dict(ids);self.m=mj;self.model=model;self.dir=Path(directory)
        self.dir.mkdir(exist_ok=False)
        self.clear=BenchClearance(mj,model,self.dir)
        self.geo=ModelGeometry(mj,model,ids['model_hash'],ids['scene_hash'])
        self.recorder=Recorder(ids,'one_private_MjData','one_process_monotonic_ns',surface=self.geo.surface,clearance_set_hash=self.clear.roster.sha256,evidence_kind='actual isolated native boundary')
        self.j=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n) for n in AXES]
        self.act=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_ACTUATOR,n+'_act') for n in AXES]
        self.last_event=-1;self.last_step=None
    def sample(self,data,clock,reference_event,*,forward_dynamics):
        # Caller owns the boundary lock. Re-evaluate at current post-step qpos/qvel;
        # previous mj_step may have left forces/FK evaluated at the preceding state.
        step=clock.step; sim=round(data.time*1.e9)
        if sim!=clock.sim_ns or (self.last_step is not None and step!=self.last_step+1):raise ValueError('missing_or_wrong_sample')
        self.last_step=step
        start=time.monotonic_ns()
        live=data
        original=np.r_[live.qpos,live.qvel,live.ctrl,live.time].copy()
        data=copy.copy(live)
        if any(np.shares_memory(getattr(live,k),getattr(data,k)) for k in ('qpos','qvel','ctrl','qacc_warmstart')):
            raise ValueError('measurement_data_not_private')
        if forward_dynamics:
            if self.m.get_mjcb_control() is not None:raise ValueError('control callback present')
            for f in [self.m.mj_fwdPosition,self.m.mj_fwdVelocity,self.m.mj_fwdActuation,self.m.mj_fwdAcceleration,self.m.mj_fwdConstraint]:
                f(self.model,data)
        else:self.m.mj_kinematics(self.model,data)
        c,pairs=self.clear.read(data,step)
        q=data.qpos[self.model.jnt_qposadr[self.j]].copy()
        dq=data.qvel[self.model.jnt_dofadr[self.j]].copy()
        qref=np.asarray(reference_event['q_reference8'])
        assert all(reference_event.get(k)==v for k,v in self.ids.items())
        if not np.array_equal(np.r_[live.qpos,live.qvel,live.ctrl,live.time],original):raise ValueError('state_or_ctrl_changed_during_sampling')
        geom=self.geo.read(data,step,clearance=c)
        if geom['q8_sha256']!=pairs['q8_sha256']:raise ValueError('wrong_geometry_state')
        path=self.dir/('fcl_%08d.json'%step)
        with path.open('x') as f:json.dump(pairs,f,allow_nan=False); f.flush();os.fsync(f.fileno())
        row=dict(**self.ids,source_step=step,sim_ns=sim,simulation_time_s=data.time,sample_wall_ns=start,
            fcl_received_wall_ns=time.monotonic_ns(),q_reference8=qref.tolist(),q_actual8=q.tolist(),dq_actual8=dq.tolist(),
            dq_reference8=reference_event['dq_reference8'],q_error8=(q-qref).tolist(),ctrl8=data.ctrl[self.act].tolist(),
            qdd8=data.qacc[self.model.jnt_dofadr[self.j]].tolist() if forward_dynamics else None,
            actuator_force8=data.actuator_force[self.act].tolist() if forward_dynamics else None,
            generalized_actuator_force8=data.qfrc_actuator[self.model.jnt_dofadr[self.j]].tolist() if forward_dynamics else None,
            dynamics_derivation='zero-time forward dynamics at sampled state, current control' if forward_dynamics else 'unavailable',
            stop_state=reference_event['state'],stop_id=reference_event['stop_id'],stop_latched=reference_event['stop_latched'],
            reference_owner=reference_event['reference_owner'],reference_index=reference_event['reference_index'],geometry=geom,
            minimum_clearance=c['minimum_m'],closest_pair=c['pair'],all_85_pairs_status='COMPLETE' if c['full_coverage'] and c['count']==85 else 'INCOMPLETE',
            clearance=c,all_pairs_file=path.name,evidence_scope='native sample at one frozen boundary')
        with (self.dir/'boundary.jsonl').open('a') as f:f.write(json.dumps(row,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
        row["pair_evidence"]=pairs  # same immutable boundary; full copy is stored separately above
        return row
    def ingest(self,owner_events,sample):
        for e in owner_events:
            if e['event_index']<=self.last_event:continue
            self.recorder.ingest_owner(e,geometry=sample['geometry'] if e['event']=='feedback' else None)
            self.last_event=e['event_index']
    def close(self):
        self.recorder.write(self.dir/'metrics')
        extra=[]
        for result in self.recorder.summarize()['stops']:
            times=result['event_stamps']
            a,b=times.get('stop_request'),times.get('all_settled')
            extra.append(dict(stop_id=result['stop_id'],
                request_to_all_settled_sim_ns=b['sim_ns']-a['sim_ns'] if a and b else None,
                request_to_all_settled_wall_ns=b['wall_ns']-a['wall_ns'] if a and b else None,
                validity='observed_at_samples' if a and b else 'UNKNOWN_missing_event',
                wall_domain='native owner receipt; use the separate async publication stamp when applicable'))
        (self.dir/'request_to_all_settled.json').write_text(json.dumps(extra,indent=2))
        self.clear.close()
