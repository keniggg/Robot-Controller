"""Read-only snapshots of an actual request-derived prediction rollout.

The physics owner alone steps. This observer reads mj_getState and publishes
immutable scene data plus atomic state updates for the existing GET server.
"""
from copy import deepcopy
import json
from pathlib import Path
import time
import uuid

from .evidence import reference, write_new
from .publication import validate_state
from .experiment_capture import atomic_json

LABELS = dict(initialization='初始化', opening='打开夹爪', pregrasp='预抓取运动',
    approach='接近目标', grasp='下降到夹持位', support_preparation='支撑检查',
    closing='闭合夹爪', lift='抬升检查', lift_hold='抬升后保持原指令（诊断）')


class PredictionDisplay:
    def __init__(self, rollout, run_id):
        if not run_id.startswith('mujoco-') or uuid.UUID(run_id[7:]).hex != run_id[7:]:
            raise ValueError('fresh MuJoCo display identity required')
        self.r=rollout;self.root=rollout.output;self.scene=self.root/'scene'
        self.run_id=run_id;self.sequence=0;self.next_time=0.;self.next_wall_ns=0;self.last=None
        mj=rollout.mj;m=rollout.m
        self.spec=int(mj.mjtState.mjSTATE_INTEGRATION)
        self.size=int(mj.mj_stateSize(m,self.spec))
        self.manifest=deepcopy(rollout.owner.manifest)
        self.manifest.update(run_id=run_id,schema=1,mujoco_version='3.2.3',
            capture_kind='a_dynamic_component',hardware_connected=False,
            model_sha256=rollout.model_ref['sha256'],nq=int(m.nq),nv=int(m.nv),nu=int(m.nu),
            state_spec=self.spec,state_size=self.size,
            view_label='A request-derived prediction / real mj_step / not an autonomous task',
            prediction_only=True,full_autonomous_grasp=False,
            publication_policy=dict(maximum_live_wall_hz=25,minimum_simulation_interval_sec=.04,
                physics_stepping_throttled=False,intentional_sleep_sec=0.,terminal_state_always_published=True),
            frames_scope='one actual initialization snapshot; complete trajectory stored separately',
            files={'model.xml':rollout.model_ref['sha256'],**rollout.owner.assets})
        if getattr(rollout, 'stop_after_closure', False):
            self.manifest.update(evaluation_scope='through_closure',
                requested_endpoint='loaded_opposed_closure', lift_tested=False)
        self.stream=(self.root/'display_states.jsonl').open('x',buffering=1024*1024)
        initial=self.capture('between_live_cycles')
        write_new(self.scene/'frames.json',[initial])
        self.manifest['files']['frames.json']=reference(self.scene/'frames.json')['sha256']
        write_new(self.scene/'manifest.json',self.manifest)
        atomic_json(self.root/'latest.json',initial);self.last=initial
        write_new(self.root/'publication_ready.json',dict(run_id=run_id,
            manifest=reference(self.scene/'manifest.json')))

    def capture(self, mode):
        r=self.r;m,d,mj,np=r.m,r.d,r.mj,r.np
        numerical=r.owner.manifest.get('numerical_diagnostic')
        closure_only=getattr(r, 'stop_after_closure', False)
        values=np.empty(self.size);mj.mj_getState(m,d,values,self.spec)
        if not np.isfinite(values).all():raise ValueError('nonfinite prediction display state')
        joints=[]
        for i,name in enumerate(r.owner.arm_names+('left_finger','right_finger')):
            joints.append(dict(name=name,kind='hinge' if i<6 else 'slide',
                position=float(d.qpos[r.qadr[i]]),velocity=float(d.qvel[r.dofs[i]]),
                command=float(d.ctrl[r.actuators[i]]),effort=float(d.actuator_force[r.actuators[i]])))
        return dict(schema=1,run_id=self.run_id,model_sha256=r.model_ref['sha256'],
            state=values.tolist(),sequence=self.sequence,cycle=0,phase=r.phase,
            simulation_time_sec=float(d.time),contact_count=int(d.ncon),mode=mode,
            real_mj_step_calls=r.steps,producer_monotonic_ns=time.monotonic_ns(),
            prediction_only=True,full_autonomous_grasp=False,hardware_connected=False,
            telemetry=dict(schema=1,joints=joints,rgbd=None,
                task=dict(current_phase=r.phase,summary=('闭合前物理验证（抬升未测试）：' if closure_only else ('接触数值对照（'+numerical['factor']+'）：' if numerical else '抓取预测物理对照：'))+LABELS.get(r.phase,r.phase),
                    autonomous_grasp_started=False,full_task_success=None,
                    evaluation_scope='through_closure' if closure_only else 'prediction_diagnostic',
                    lift_tested=False if closure_only else None,
                    blockers=['本轮复用原请求；完整视觉、补视决策和任务闭环尚未验收']),
                observation_decision=dict(state='not_evaluated',label='本轮未重新判定补视',
                    reason='显示原规划请求的独立物理检验，不代表完整任务已执行。',
                    reevaluated_in_current_run=False),
                physical_fidelity=dict(engine='MuJoCo 3.2.3',physics_source='Ubuntu real mj_step',
                    qpos_prescribed_during_stepping=False,target_freejoint=True,
                    object_attachment=False,support_moved=False,hardware_calibrated=False,
                    fidelity_level=('A CAD／原材料与驱动；'+numerical['factor']+' 数值诊断，未验收' if numerical else 'A CAD／原物理数值；未完成硬件动态标定'),
                    numerical_diagnostic=numerical,
                    timestep_sec=float(m.opt.timestep),gravity_m_s2=m.opt.gravity.tolist())))

    def update(self):
        if self.r.d.time+1e-12<self.next_time:return
        if self.last is not None and self.last['real_mj_step_calls']==self.r.steps:return
        # Fast physics must not turn a 25 Hz display into hundreds of durable
        # publications per wall second. All physical checks/trace rows remain
        # per-step; this observer neither sleeps nor advances the world.
        now=time.monotonic_ns()
        if now<self.next_wall_ns:return
        self.next_wall_ns=now+40_000_000
        self.sequence+=1;self.next_time=float(self.r.d.time)+.04
        frame=self.capture('live_mj_step');validate_state(frame,self.manifest)
        with self.r.timings.measure('display_state_serialization'):
            raw=json.dumps(frame,allow_nan=False,separators=(',',':'))+'\n'
        with self.r.timings.measure('display_state_publication'):
            self.stream.write(raw);atomic_json(self.root/'latest.json',frame)
        self.last=frame

    def finish(self):
        # A terminal observation changes mode, never manufactures a step.
        if self.last is not None:
            if self.r.steps>self.last['real_mj_step_calls']:
                self.sequence+=1
            frame=self.capture('finished_mj_step');frame['phase']='finished'
            validate_state(frame,self.manifest)
            atomic_json(self.root/'latest.json',frame);self.last=frame
        self.stream.close()
