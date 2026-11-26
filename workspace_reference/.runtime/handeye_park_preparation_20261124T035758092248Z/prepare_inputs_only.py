"""Freeze already computed canonical observations; never solve or re-detect."""
import ast
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import sys
import time

P = Path(__file__).resolve().parent
ROOT = Path('/home/zhuyupei/alicia_wa_full')
W = ROOT / '.worktrees/protocol-v3-upgrade'
M = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
OLD = ROOT / '.runtime/handeye_diagnostic_current_mount_20261124_a02'
ROLL = ROOT / '.runtime/handeye_external_wide_rotation_20261124_a01'
SIDE = ROOT / '.runtime/handeye_external_second_axis_20261124_a01'
SIDE_INCREMENT = ROOT / '.runtime/handeye_external_second_axis_increment_20261124_a01'
INCREMENT_SHA256 = {
    9: '4a8ffa5da88792add3b0c3d3e7d141150938d1eb5f0a22dc52f196f2ae7a0049',
    10: '0725531cfb5ed2f2da55020bf00c2e0ca4d7de53662b686914b7db60359c9dc2',
    11: '0599091cc7c7ee65162f3c170deabd9020588a48424cde28b95eb4e257202b3d',
}


def read(p):
    return json.loads(Path(p).read_text())


def sha(p):
    h = hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def save(name, value):
    with (P / name).open('x') as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')


def need(value, why):
    if not value:
        raise ValueError(why)


def bind_observation(o, raw_sources, canonical_file, logical_id, group, role):
    sources = {str(Path(p).resolve()): h for p, h in raw_sources.items()}
    sources[str(canonical_file.resolve())] = sha(canonical_file)
    for f, h in sources.items():
        need(sha(f) == h, 'source changed: ' + f)
    row = dict(logical_id=logical_id, station=o['station'], group=group, role=role,
               original_role=o['role'], status='available', stamp_ns=o['stamp_ns'],
               q_rad=o['q_rad'], T_camera_board=o['T_camera_board'],
               source_bindings=sources, canonical_quality_verified=True)
    for k in ('accepted_stamp_ns', 'bracketing_joint_stamps', 'camera_model_fingerprint',
              'rgb_payload_sha256', 'corner_ids', 'source_uv', 'rms_px'):
        if k in o:
            row[k] = o[k]
    return row


def main():
    # Parse the prepared entry without importing it or invoking any solver.
    ast.parse((P / 'park_once.py').read_text())
    old_input = OLD / 'approved_inputs.json'
    old_canonical = OLD / 'result/canonical_observations.json'
    records = {r['station']: r for r in read(old_input)['records']}
    canonical = read(old_canonical)
    roles, observations, missing = [], [], []
    for o in canonical:
        r = records[o['station']]
        need((r['role'], r['group']) == (o['role'], o['group']), 'old role/group changed')
        logical = 'existing/' + o['station']
        roles.append(dict(logical_id=logical, group=o['group'], role=o['role'],
                          station=o['station'], previous_role=o['role']))
        sources = dict(r.get('sources', {}))
        sources[str(old_input)] = sha(old_input)
        observations.append(bind_observation(o, sources, old_canonical, logical, o['group'], o['role']))
    need(len(canonical) == 28, 'old canonical count changed')
    for i in range(1, 11):
        p = ROLL / ('station_%02d.json' % i)
        o = read(p)
        role = 'heldout_roll_whole_station' if i in (3, 6, 10) else 'training'
        logical = 'roll/%02d' % i
        roles.append(dict(logical_id=logical, group='board_20261124', role=role,
                          station=o['station'], previous_role=o['role']))
        observations.append(bind_observation(o, o['sources'], p, logical, 'board_20261124', role))
    order = [4, 5, 4, 6, 4, 4, 4, 5, 4, 6, 4, 4, 5, 4, 6, 4, 4, 5, 4, 4, 6]
    for i, joint in enumerate(order, 1):
        prefix = ('handeye_wide_second_axis_20261124T034158984202Z' if i <= 8
                  else 'handeye_wide_second_axis_fast_20261124T035404646969Z')
        station = prefix + '_s%02d_j%d' % (i, joint)
        logical = 'second_axis/%02d' % i
        role = 'training' if i <= 12 else 'heldout_second_axis_later_block'
        roles.append(dict(logical_id=logical, group='board_20261124', role=role,
                          station=station, previous_role='external_postfreeze_whole_station'))
        p = SIDE / ('station_%02d.json' % i)
        if i in (8, 12):
            terminal = M / station / 'terminal.json'
            t = read(terminal)
            need(t['status'] == 'failed', 'expected failed episode changed')
            missing.append(dict(logical_id=logical, station=station, group='board_20261124', role=role,
                 status='unavailable', reason=t.get('reason'), evidence_path=str(terminal),
                 evidence_sha256=sha(terminal), commands_published=t['commands_published'],
                 interpretation='Failed episode: no accepted post-hold canonical observation; not substituted.'))
        elif i <= 12:
            if i in INCREMENT_SHA256:
                p = SIDE_INCREMENT / ('station_%02d.json' % (i - 8))
                need(sha(p) == INCREMENT_SHA256[i], 'new canonical handoff hash mismatch')
            o = read(p)
            need(o['station'] == station, 'second axis station mismatch')
            observations.append(bind_observation(o, o['sources'], p, logical, 'board_20261124', role))
        else:
            need(not (M / station / 'terminal.json').exists(), 'later block appeared; freeze actual status explicitly first')
            missing.append(dict(logical_id=logical, station=station, group='board_20261124', role=role,
                 status='unavailable', reason='Not acquired under this planned identity by the training-input freeze; future reorder stations are a distinct wholly external group.',
                 evidence_path=str(P / 'UNAVAILABLE_AT_FREEZE.json'), evidence_sha256=None))
    save('UNAVAILABLE_AT_FREEZE.json', dict(recorded_time_ns=time.time_ns(),
         planned_missing=missing, solver_calls=0,
         source='Parent froze completed second-axis 1-7,9-11 as training; 8/12 failed; all future reorder observations external.'))
    for r in missing:
        if r['evidence_sha256'] is None:
            r['evidence_sha256'] = sha(P / 'UNAVAILABLE_AT_FREEZE.json')
    by = {r['logical_id']: r for r in observations + missing}
    need(len(by) == len(roles) == 59, 'planned identity count mismatch')
    rows = [by[r['logical_id']] for r in roles]
    train = [r for r in rows if r['group'] == 'board_20261124' and r['role'] == 'training' and r['status'] == 'available']
    need(len(train) == 30, 'expected frozen 13+7+10 current-board training stations')
    save('FROZEN_ROLES.json', dict(records=roles, policy='Separate new PARK plan: original e690 evidence is unchanged; roles are not rewritten in original files. Existing heldout roles remain heldout. Old board training role is retained only as that old group reference, never used for PARK X.'))
    import numpy as np
    sys.path.insert(0, '/home/zhuyupei/.local/lib/python3.8/site-packages')
    import cv2
    sys.path.pop(0)
    need(cv2.__version__ == '4.13.0', 'canonical OpenCV version mismatch')
    cv2.setNumThreads(1)
    (P / 'opencv_4_13_calibrateHandEye_doc.txt').write_text(cv2.calibrateHandEye.__doc__)
    (P / 'opencv_4_13_build_information.txt').write_text(cv2.getBuildInformation())
    cvbinary = Path(cv2.__file__).parent / 'cv2.abi3.so'
    runtime = [Path(sys.executable).resolve(), Path(np.__file__).resolve(),
               Path(np.core._multiarray_umath.__file__).resolve(), Path(cv2.__file__).resolve(), cvbinary.resolve()]
    bindings = [dict(path=str(p), sha256=sha(p)) for p in runtime]
    metric = W / '.runtime/audit_joint_metric_identifiability.py'
    urdf = W / '.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
    need(sha(metric) == '8e1d5b534d71d5f11d2c0599c0f76f0f24c58ab8ab7111906714f59d36a21524', 'original FK source mismatch')
    need(sha(urdf) == '7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0', 'paired URDF mismatch')
    plan = dict(scope='SINGLE_STANDARD_PARK_DIAGNOSTIC_NOT_ACCEPTANCE_OR_DEPLOYMENT',
       method='OpenCV.CALIB_HAND_EYE_PARK', method_enum=1, solver_calls_allowed=1,
       training_board_group='board_20261124', runner_sha256=sha(P / 'park_once.py'),
       roles_sha256=sha(P / 'FROZEN_ROLES.json'), preparation_sha256=sha(__file__),
       opencv_python_root='/home/zhuyupei/.local/lib/python3.8/site-packages',
       opencv_version=cv2.__version__, numpy_version=np.__version__, python_version=sys.version,
       runtime_bindings=bindings, metric_source=str(metric), metric_sha256=sha(metric),
       urdf=str(urdf), urdf_sha256=sha(urdf),
       frames=dict(A='T_base_link_tool0: gripper2base', B='T_camera_link_board: target2cam',
                   X='T_tool0_camera_link: cam2gripper', equation='Y_group=A_i X B_i',
                   translation_unit='metre', rotation='proper 3x3 rotation matrix; no Euler reinterpretation',
                   K='Original recorded runtime intrinsics already consumed by frozen canonical PnP; K is not an input to calibrateHandEye.',
                   optical='B is already camera_link; do not apply OPT twice.'),
       groups='Only board_20261124 raw absolute poses enter one OpenCV call. Every other board placement has an independent Y; no cross-group motion pairs, alignment or shared Y.',
       split='Current original13 training + roll01,02,04,05,07,08,09 + second-axis01-07,09-11 =30. All existing heldout retain role. Roll03,06,10 heldout. Second13-21 reserved heldout but not acquired. Any reorder group entirely external.',
       missing='s08 and s12 retain failure evidence; unavailable observations are not substituted or promoted.',
       external='Old board_20261123 group, historical grasp failures and c01-c35 entire group remain external. Scores cannot change method, training identities or weights.',
       no_tuning='No nonlinear position/rotation weights, initial X, alternative method, optimization or retry. Native PARK separates rotation and translation.',
       numerical_preflight='Same-group relative motions only. Two nonparallel rotation axes required by OpenCV doc; report A/B rotation singular values, translation system and PARK rotation moment ranks at fixed relative tolerance1e-7. Stop if deficient/nonfinite.',
       source_limits='Installed OpenCV4.13 native API+doc/binary bound; local C++ implementation source for that binary not present. System4.2 header is supplementary interface evidence only, not the executing binary.',
       evaluation='Freeze X before external evaluation. Per-board Y from that group preassigned reference subset only; no new X fit from evaluation. Old success/failure thresholds unchanged.',
       cpu_threads=1, no_ros=True, physical_commands=0)
    save('FROZEN_PLAN.json', plan)
    save('solver_inputs.json', dict(sealed=True, capture_complete=True,
         capture_complete_scope='The 30 selected completed training stations are frozen; this does not assert live collection elsewhere has stopped.',
         plan_sha256=sha(P / 'FROZEN_PLAN.json'), records=rows))
    save('single_execution_authorization.json', dict(scope='single_offline_park_diagnostic',
         authorize_single_fit=True, plan_sha256=sha(P / 'FROZEN_PLAN.json'),
         inputs_sha256=sha(P / 'solver_inputs.json'), runner_sha256=sha(P / 'park_once.py'),
         output=str(P / 'result'), training_logical_ids=[r['logical_id'] for r in train],
         approval_source='Parent /root explicit one-time offline PARK authorization, 2026-11-24 current turn',
         approval_text='在完成PARK来源/坐标/旋转激励秩核对和训练输入冻结后，执行一次标准PARK诊断求解；仅当前board_20261124原training+指定roll训练+10个第二方向完成站；rank不足或非有限则停不换方法；不连接ROS设备。'))
    save('preparation_report.json', dict(records=len(rows), available=len(observations), unavailable=len(missing),
         training_current_board=len(train), counts=dict(Counter((r['group']+' / '+r['role']+' / '+r['status']) for r in rows)),
         solver_calls=0, runner_syntax='AST parse passed', source_bindings_verified=True,
         plan_sha256=sha(P / 'FROZEN_PLAN.json'), inputs_sha256=sha(P / 'solver_inputs.json')))
    print(json.dumps(read(P / 'preparation_report.json'), indent=2))


if __name__ == '__main__':
    main()
