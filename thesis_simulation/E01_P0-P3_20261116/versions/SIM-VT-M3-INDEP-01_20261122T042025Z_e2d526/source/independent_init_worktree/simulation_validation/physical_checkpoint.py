"""Initialize a new isolated session from completed measured physics.

No task/target identity, plan lease or arrival authority is restored. Only
integration state is initialized, with a declared new-session clock.
"""
import json
from pathlib import Path

from .evidence import checked_path, read_json, reference, write_new
from .motion_stage_component import MotionStage


def validate_completed_round(result, manifest, snapshot):
    if (result.get('termination')!='completed' or result.get('numeric_and_limits_completed') is not True
            or result.get('stability_qualified') is not True
            or result.get('qpos_written_after_reset') is not False):
        raise ValueError('completed guarded physical round required')
    if (result['run_id']!=manifest['run_id'] or snapshot['run_id']!=result['run_id']
            or snapshot['model_sha256']!=manifest['model_sha256']
            or snapshot['real_mj_step_calls']!=result['metrics']['physical_steps']
            or snapshot['round_step']!=result['metrics']['physical_steps']
            or snapshot['real_mj_step_calls']<=0
            or abs(snapshot['simulation_time_sec']-result['metrics']['simulated_sec'])>1e-9):
        raise ValueError('completed physical checkpoint identity/progress differs')


class PhysicalCheckpoint:
    restore=MotionStage.restore

    def __init__(self, baseline_path, context, output):
        baseline_path=Path(baseline_path)
        baseline_ref=reference(baseline_path);baseline=read_json(baseline_ref)
        source_manifest=reference(baseline_path.parent.parent/'scene/manifest.json')
        manifest=read_json(source_manifest)
        for key in ('model_sha256','nq','nv','nu','state_spec','state_size'):
            if manifest[key]!=context['manifest'][key]:
                raise ValueError('physical checkpoint model/layout mismatch: '+key)
        if baseline['model']['sha256']!=manifest['model_sha256']:
            raise ValueError('completed result/model identity differs')
        checked_path(baseline['configuration'])
        trajectory=checked_path(baseline['raw_trajectory'])
        last=None
        with trajectory.open() as source:
            for line in source:last=line
        if last is None:raise ValueError('empty completed physics trajectory')
        self.snapshot=json.loads(last)
        validate_completed_round(baseline,manifest,self.snapshot)
        self.c=context
        mj,np,model=context['mj'],context['np'],context['model']
        if len(self.snapshot['state'])!=manifest['state_size'] or not np.isfinite(self.snapshot['state']).all():
            raise ValueError('nonfinite or incomplete recorded integration state')
        scratch=mj.MjData(model);self.restore(scratch)
        measured=baseline['observed']['last']
        qadr=[model.jnt_qposadr[j] for j in context['joints']]
        if (not np.array_equal(scratch.qpos[qadr],measured['joint_qpos'])
                or not np.array_equal(scratch.ctrl,measured['ctrl'])):
            raise ValueError('checkpoint state differs from sealed last measurement')
        context['targets'][:]=scratch.ctrl[context['actuators']]
        self.audit=dict(schema=1,baseline=baseline_ref,source_manifest=source_manifest,
            source_trajectory=baseline['raw_trajectory'],source_run_id=manifest['run_id'],
            source_simulation_time_sec=self.snapshot['simulation_time_sec'],
            source_producer_utc_ns=self.snapshot['producer_utc_ns'],source_round_step=self.snapshot['round_step'],
            source=reference(Path(__file__)),model_sha256=manifest['model_sha256'],
            control_restored_from_actual_state=True,non_time_integration_state_preserved=True,
            task_history_restored=False,source_timestamps_rewritten=False,
            scope='new sensor/task session at actual endpoint; not continuation of old task leases')
        write_new(Path(output)/'physical_initial_checkpoint.json',self.audit)
