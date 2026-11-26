"""Hold actual recorded controls in the existing guarded physical worker.

This is a bounded dynamics diagnosis, not a planner, task or hardware model
qualification. All state is restored only at initialization; no gains, force
limits, constraint parameters or acceptance thresholds are changed.
"""
import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .evidence import checked_path, reference, write_new
from .motion_stage_component import MotionStage

KIND = 'recorded_control_hold_diagnostic'


def validate_config(cfg, manifest, duration):
    if (cfg.get('kind') != KIND or cfg.get('prepared') is not True
            or cfg.get('execution_authorized') is not False):
        raise ValueError('explicit non-task hold diagnostic required')
    required = cfg.get('required_sim_sec')
    if (type(required) not in (int, float) or not math.isfinite(required)
            or not 0 < required <= 10. or duration != required):
        raise ValueError('hold diagnostic has a frozen horizon of at most 10 seconds')
    for key in ('model_sha256', 'state_spec', 'state_size'):
        if cfg.get(key) != manifest[key]:
            raise ValueError('hold checkpoint model/state layout mismatch: '+key)


def prepare(baseline_path, output):
    baseline = json.loads(baseline_path.read_bytes())
    configuration = json.loads(checked_path(baseline['configuration']).read_bytes())
    manifest_path = baseline_path.parent.parent/'scene/manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    trajectory = checked_path(baseline['raw_trajectory'])
    if (baseline['run_id'] != manifest['run_id'] or baseline.get('qpos_written_after_reset') is not False
            or baseline['metrics']['physical_steps'] < 100):
        raise ValueError('closed, real physical trajectory required')
    total = baseline['metrics']['physical_steps']
    selected = {0: None, total//2: None, total-50: None}
    selected[0] = json.loads((manifest_path.parent/'frames.json').read_bytes())[0]
    with trajectory.open() as stream:
        for row_number, line in enumerate(stream, 1):
            if row_number in selected:
                row = json.loads(line)
                if row['round_step'] != row_number:
                    raise ValueError('trajectory step indexing differs')
                selected[row_number] = row
    cases = []
    for step, frame in selected.items():
        if frame is None or frame['run_id'] != baseline['run_id'] or frame['model_sha256'] != manifest['model_sha256']:
            raise ValueError('actual checkpoint missing or inconsistent')
        directory = output/('step_%06d'%step); directory.mkdir()
        checkpoint = write_new(directory/'checkpoint.json', frame)
        cfg = dict(schema=1, kind=KIND, prepared=True, execution_authorized=False,
            checkpoint=checkpoint, baseline=reference(baseline_path),
            configuration=baseline['configuration'], source_manifest=reference(manifest_path),
            source=reference(Path(__file__)), source_trajectory=baseline['raw_trajectory'],
            source_round_step=step, source_run_id=baseline['run_id'],
            source_simulation_time_sec=frame['simulation_time_sec'],
            model_sha256=manifest['model_sha256'], state_spec=manifest['state_spec'], state_size=manifest['state_size'],
            required_sim_sec=10., max_wall_sec=30.,
            engineering_stability_criteria=configuration['engineering_stability_criteria'],
            intervention='hold the actual checkpoint ctrl, restore all non-time state once; new session time starts at zero',
            criteria='unchanged a_physics_worker physical, contact and stability guards',
            success=None, complete_task_trials=0, hardware_connected=False)
        cases.append(write_new(directory/'prepared.json', cfg))
    result = dict(schema=1, kind='bounded_recorded_control_hold_study', cases=cases,
        baseline=reference(baseline_path), max_cases=3, physical_steps_executed=0,
        immutable_source_timestamps=True, published_to_windows=False)
    write_new(output/'results.json', result)
    print(json.dumps(result, ensure_ascii=False))


class CheckpointHold:
    restore = MotionStage.restore

    def __init__(self, record, context, duration):
        self.c=context; self.config=json.loads(Path(record).read_bytes()); cfg=self.config
        validate_config(cfg, context['manifest'], duration)
        for key in ('checkpoint','baseline','configuration','source_manifest','source','source_trajectory'):
            checked_path(cfg[key])
        self.snapshot=json.loads(checked_path(cfg['checkpoint']).read_bytes())
        if (self.snapshot['run_id'] != cfg['source_run_id']
                or self.snapshot['model_sha256'] != cfg['model_sha256']
                or len(self.snapshot['state']) != cfg['state_size']
                or not np.isfinite(self.snapshot['state']).all()):
            raise ValueError('hold checkpoint identity or values differ')
        mj=context['mj']; model=context['model']; scratch=mj.MjData(model)
        self.restore(scratch)
        self.held=scratch.ctrl[context['actuators']].copy(); context['targets'][:]=self.held
        self.phase='gravity_hold'; self.velocity=np.zeros(6); self.steps=0
        self.output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        self.trace=self.output/'hold_constraints.jsonl'
        self.adapter=SimpleNamespace(mj=mj,m=model,phase=self.phase,
            qadr=np.array([model.jnt_qposadr[j] for j in context['joints']]),
            dofs=np.array([model.jnt_dofadr[j] for j in context['joints']]),
            actuators=context['actuators'],
            mimic_eq_id=mj.mj_name2id(model,mj.mjtObj.mjOBJ_EQUALITY,'A_urdf_finger_mimic'))

    def command(self, seconds):
        if not math.isfinite(seconds) or seconds < 0: raise ValueError('invalid physical time')
        return self.held.copy()

    def observe(self, measurement, data):
        from .a_twin_evaluator import _Rollout
        from .trajectory_component import motion_contact_failure
        self.steps += 1
        self.adapter.d=data; self.adapter.steps=self.steps
        row=_Rollout.constraint_diagnostics(self.adapter)
        with self.trace.open('a') as stream:
            stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
        return motion_contact_failure(measurement['contact_pairs'])

    def status(self, phase=None):
        return dict(kind=KIND,current_phase=phase or self.phase,autonomous_grasp_started=False,
            summary='从真实轨迹检查点保持原指令，诊断夹指约束偏差；不执行抓取',
            stages=[dict(id='hold',label='原指令持位诊断',status='running')],
            blockers=['仅诊断模型与驱动，不能作为完整任务或硬件标定通过'])

    def evaluate(self, measurement, termination, simulated):
        return dict(passed=bool(termination=='completed' and simulated+1e-9>=self.config['required_sim_sec']),
            termination=termination,kind=KIND,physical_steps=self.steps,
            source_checkpoint=self.config['checkpoint'],constraint_diagnostics=reference(self.trace) if self.trace.exists() else None,
            hardware_calibrated=False,complete_task_trials=0,grasp_success=None,execution_authorized=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    prepare(args.baseline,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))


if __name__=='__main__':main()
