#!/usr/bin/env python3
"""Create the final P0 evidence index from the verified zero-step receipt."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RECEIPT = ROOT / 'audit/p0_zero_step_receipt.json'
SCENES = {
    'P1': '受守卫先导观测、接近与可用采集边界',
    'T1': '目标完全出画后重新入画',
    'T2': '单一方向部分裁切与重新显露',
    'T3': '另一初态或相机方向的部分裁切与重新显露',
    'T4': '靠近边界且相机运动无明显新增可见区',
    'T5': '新初态下同时有当前视觉和非零抽象触觉的接触',
    'T6': '另一初态下的接触、YOLO漏检和跟踪机会',
}
BLOCKERS = [
    '冻结 source1562 无此 carton 的独立场景装配入口及模型绑定',
    '缺同一 carton 初态/规划场景/原生轨迹的 NativeMoveIt/FCL、仿真连续碰撞和限位守卫结果',
    '需要闭合组件时尚无合法前序原 worker 运动写出的同模型检查点及对应接触证明',
]
STATUS = dict(P0='BLOCKED', P1='NOT_RUN', P2='NOT_ENTERED', P3='NOT_RUN', P4='NOT_EVALUATED',
              P5_formal_M0_M6='HOLD', new_trials=0, new_independent_source_groups=0, mj_step_calls=0,
              rgbd_frames=0, rgbd_renders=0, yolo_inferences=0, tracking_evaluations=0,
              quality_gate_evaluations=0, hardware_connections=0, new_native_plan_executions=0,
              training_jobs=0, C0_C4_experiments=0, historical_gate_1='BLOCKED_AT_GATE_1',
              current_carton_motion_admitted=False)


def write_json(relative, record):
    with (ROOT / relative).open('x', encoding='utf-8') as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2)
        stream.write('\n')


def write_csv(relative, headers, rows):
    with (ROOT / relative).open('x', encoding='utf-8', newline='') as stream:
        out = csv.writer(stream)
        out.writerow(headers)
        out.writerows(rows)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stamp():
    return datetime.now(timezone.utc).isoformat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', required=True)
    target = parser.parse_args().version
    receipt = json.loads(RECEIPT.read_text())
    if not target.startswith('SIM-VT-INDEP-01_') or receipt['mj_step_calls'] != 0:
        raise RuntimeError('Expected a fresh INDEP version and the P0 zero-step receipt')
    inputs = receipt['verified_inputs']
    write_json('models/carton_binding_candidate.json', dict(
        status='CANDIDATE_ONLY_NOT_ADMITTED', source='audit/p0_zero_step_receipt.json',
        parent=receipt['measured_A_parent'], target=receipt['carton'],
        allowed_delta={'body': 'diagnostic_target', 'contact_geometry': 'target_obb',
                       'non_collision_side_geometry': 'carton_side_proxy',
                       'appearance_assets': ['carton_observed_texture', 'carton_surface_material', 'carton_top_skin']},
        historical_nominal_initialization_only='SIM-E02-B carton_proxy/physics_config.json and static_initial.npz',
        pilot_initialization=None, moveit_fcl_trajectory=None, planned_stage=None,
        applied_camera_render_qualification=None, matching_physical_checkpoint=None,
        runtime_adapter=None, independent_physical_path_guard=None, blockers=BLOCKERS))
    method_tokens = ('SIM-VT-QUALITY-02_', 'SIM-VT-TRACK-01_')
    source_methods = {p: meta for p, meta in inputs.items() if any(token in p for token in method_tokens)
                      and ('/scripts/' in p or '/configs/' in p)}
    detector_source = next(Path(p) for p in inputs if p.endswith('/audit/frozen_detector_runtime.json'))
    detector = json.loads(detector_source.read_text())
    required_parameters = {'conf': 0.50, 'iou': 0.45, 'imgsz': 640, 'target_class': 'carton',
                           'expected_task': 'segment', 'require_instance_mask': True}
    if any(detector['parameters'].get(key) != value for key, value in required_parameters.items()):
        raise RuntimeError('Frozen detector configuration mismatch')
    write_json('configs/frozen_inputs.json', dict(
        status='INHERITED_METHODS_VERIFIED_P2_NOT_ENTERED', method_sources=source_methods,
        detector_runtime_receipt=dict(path=str(detector_source), sha256=sha(detector_source)),
        detector_parameters=detector['parameters'], weights=inputs[detector['weight_path']],
        wrapper=inputs[detector['wrapper_path']], weights_path=detector['weight_path'],
        wrapper_path=detector['wrapper_path'], offline_mask_iou=0.5, visual_age_s=0.20,
        tactile_age_s=0.040, predicted_mask_depth_fraction=0.50, step_s=0.002,
        covered_states=['VALID', 'UNCERTAIN', 'REJECTED'],
        valid_accepted_states=['VALID'], separated_ground_truth=True, threshold_changes=False,
        launch_parameters_locked=False, task_outcomes_not_seen=True))
    write_csv('runs/coverage_status.csv',
              ['slot', 'target_event', 'launch_status', 'trial_id', 'physical_source_group',
               'started', 'real_steps', 'event_coverage', 'reason'],
              [(slot, scene, 'NOT_RUN', '', '', 0, 0, 'NOT_OBSERVED', 'P0_CARTON_ADMISSION_BLOCKED')
               for slot, scene in SCENES.items()])
    write_csv('source/input_hashes.csv', ['path', 'sha256', 'verified_against'],
              [(path, value['sha256'], value['verified_against']) for path, value in sorted(inputs.items())])
    decisions = [
        ('source_pin', 'VERIFIED', 'source/input_hashes.csv'),
        ('primitive_route', 'ORIGINAL_EVIDENCE_REFUSAL_REPRODUCED', 'audit/p0_zero_step_receipt.json'),
        ('physical_model', 'TARGET_ONLY_DIFF_FROM_R1583', 'models/carton_binding_candidate.json'),
        ('admission', 'P0_BLOCKED', 'reports/SIM-VT-INDEP-01_原平台carton场景准入报告.md'),
        ('blind_trials', 'NO_PILOT_OR_T1_T6', 'runs/coverage_status.csv'),
        ('formal_study', 'HOLD_AND_STOP', 'reports/SIM-VT-INDEP-01_正式融合研究准入判断.md'),
    ]
    with (ROOT / 'audit/decision_log.jsonl').open('x', encoding='utf-8') as stream:
        for item, status, path in decisions:
            record = dict(item=item, status=status, evidence=path, sha256=sha(ROOT / path), utc=stamp())
            stream.write(json.dumps(record, ensure_ascii=False) + '\n')
    write_json('figures/figure_manifest.json', dict(version=target, figures=[],
               reason='No pilot, independent sources, observations or evaluated predictions this round',
               evidence='runs/coverage_status.csv'))
    written = sorted(str(p.relative_to(ROOT)) for p in ROOT.rglob('*') if p.is_file())
    write_json('experiment_manifest.json', dict(name=target, scope='Carton scene admission P0',
               time_utc=stamp(), statuses=STATUS, blockers=BLOCKERS, input_count=len(inputs),
               source_lineage='source/input_hashes.csv', evidence_ledger='audit/decision_log.jsonl',
               artifacts=[dict(path=p, sha256=sha(ROOT / p)) for p in written]))
    artifacts = sorted(p for p in ROOT.rglob('*') if p.is_file())
    with (ROOT / 'SHA256SUMS').open('x', encoding='utf-8') as stream:
        for artifact in artifacts:
            stream.write(f'{sha(artifact)}  {artifact.relative_to(ROOT)}\n')


if __name__ == '__main__':
    main()
