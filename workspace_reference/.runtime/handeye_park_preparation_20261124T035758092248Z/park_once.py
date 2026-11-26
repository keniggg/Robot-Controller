"""Prepared offline PARK entry. No fitting on import/default invocation.

Requires a separately sealed observation manifest and one-use authorization.
Only the single frozen board_20261124 training group enters OpenCV.
"""
import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys
import time
import xml.etree.ElementTree as ET

os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
HERE = Path(__file__).resolve().parent


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def require(value, reason):
    if not value:
        raise ValueError(reason)


def write_new(path, value):
    with Path(path).open('x') as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')


def offline_guard(event, args):
    if event in ('socket.connect', 'socket.bind', 'socket.sendto',
                 'subprocess.Popen', 'os.system'):
        raise RuntimeError('OFFLINE_FORBIDDEN: ' + event)


def load_math(plan):
    # Same pre-existing NumPy-first/OpenCV 4.13 route used by canonical images.
    import numpy as np
    sys.path.insert(0, plan['opencv_python_root'])
    try:
        import cv2
    finally:
        sys.path.pop(0)
    cv2.setNumThreads(1)
    require(cv2.__version__ == plan['opencv_version'], 'OpenCV version changed')
    require(int(cv2.CALIB_HAND_EYE_PARK) == 1, 'PARK enum changed')
    for item in plan['runtime_bindings']:
        require(sha(item['path']) == item['sha256'], 'runtime changed: ' + item['path'])
    metric_path = Path(plan['metric_source'])
    require(sha(metric_path) == plan['metric_sha256'], 'FK source changed')
    tree = ast.parse(metric_path.read_text())
    nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))
             and n.name in ('rotation', 'MetricFk')]
    require([n.name for n in nodes] == ['rotation', 'MetricFk'], 'FK AST route changed')
    namespace = dict(np=np, math=math, ET=ET, hashlib=hashlib)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(metric_path), 'exec'), namespace)
    urdf = Path(plan['urdf'])
    require(sha(urdf) == plan['urdf_sha256'], 'URDF changed')
    return np, cv2, namespace['MetricFk'](urdf.read_text())


def matrix_checked(np, value, label):
    t = np.asarray(value, dtype=np.float64)
    require(t.shape == (4, 4) and np.isfinite(t).all(), label + ': invalid shape/nonfinite')
    require(np.max(np.abs(t[3] - [0., 0., 0., 1.])) <= 1e-12, label + ': invalid last row')
    require(np.max(np.abs(t[:3, :3].T @ t[:3, :3] - np.eye(3))) <= 1e-7,
            label + ': not orthonormal')
    require(abs(float(np.linalg.det(t[:3, :3])) - 1.) <= 1e-7, label + ': invalid determinant')
    return t


def run_once(inputs_path, authorization_path, output):
    plan_path = HERE / 'FROZEN_PLAN.json'
    plan = read(plan_path)
    require(sha(__file__) == plan['runner_sha256'], 'runner changed')
    inputs, auth = read(inputs_path), read(authorization_path)
    require(inputs.get('sealed') is True and inputs.get('capture_complete') is True,
            'final canonical inputs are not sealed/capture not closed')
    require(inputs.get('plan_sha256') == sha(plan_path), 'input plan binding mismatch')
    require(auth.get('scope') == 'single_offline_park_diagnostic', 'wrong authorization scope')
    require(auth.get('authorize_single_fit') is True, 'no single-fit authorization')
    require(auth.get('plan_sha256') == sha(plan_path), 'authorization plan mismatch')
    require(auth.get('inputs_sha256') == sha(inputs_path), 'authorization input mismatch')
    require(auth.get('runner_sha256') == sha(__file__), 'authorization runner mismatch')
    require(auth.get('output') == str(output.resolve()), 'output path not authorized')
    require(not output.exists(), 'output already exists; no retry/overwrite')
    require(not (HERE / 'PARK_INVOCATION_CONSUMED.json').exists(), 'single invocation already consumed')
    require(sha(HERE / 'FROZEN_ROLES.json') == plan['roles_sha256'], 'frozen grouping changed')
    expected = {r['logical_id']: r for r in read(HERE / 'FROZEN_ROLES.json')['records']}
    rows = inputs['records']
    require(len(rows) == len(expected) and {r['logical_id'] for r in rows} == set(expected),
            'planned identities missing/duplicated')
    for row in rows:
        e = expected[row['logical_id']]
        require(row['group'] == e['group'] and row['role'] == e['role'], 'role/group changed')
        require(row['status'] in ('available', 'unavailable'), 'unclosed observation status')
        if row['status'] == 'unavailable':
            require(row.get('reason') and row.get('evidence_path') and row.get('evidence_sha256'),
                    'missing actual failure/unavailability evidence')
            require(sha(row['evidence_path']) == row['evidence_sha256'], 'unavailability evidence changed')
    np, cv2, fk = load_math(plan)
    train = []
    for row in rows:
        if row['status'] != 'available':
            continue
        require(row.get('canonical_quality_verified') is True, 'canonical source quality not verified')
        require(row.get('source_bindings'), 'source bindings missing')
        for p, h in row['source_bindings'].items():
            require(sha(p) == h, 'canonical input/source changed: ' + p)
        require(type(row['stamp_ns']) is int, 'original integer stamp required')
        q = np.asarray(row['q_rad'], dtype=np.float64)
        require(q.shape == (6,) and np.isfinite(q).all(), 'invalid six measured joints')
        a = matrix_checked(np, fk(q), 'A=T_base_tool')
        b = matrix_checked(np, row['T_camera_board'], 'B=T_camera_link_board')
        if 'T_base_tool' in row:
            require(np.max(abs(a - np.asarray(row['T_base_tool']))) < 1e-8, 'measured FK domain mismatch')
        if row['group'] == plan['training_board_group'] and row['role'] == 'training':
            train.append((row, a, b))
    require(len(train) >= 3, 'fewer than three training poses')
    require([r['logical_id'] for r, _, _ in train] == auth.get('training_logical_ids'),
            'final actual training list not explicitly bound')
    # Diagnose numeric observability without fitting X; preserve all frozen poses.
    va, vb, translation_lhs = [], [], []
    for i in range(len(train)):
        for j in range(i + 1, len(train)):
            a = np.linalg.inv(train[j][1]) @ train[i][1]
            b = train[j][2] @ np.linalg.inv(train[i][2])
            va.append(cv2.Rodrigues(a[:3, :3])[0].ravel())
            vb.append(cv2.Rodrigues(b[:3, :3])[0].ravel())
            translation_lhs.append(a[:3, :3] - np.eye(3))
    rotation_a_sv = np.linalg.svd(np.asarray(va), compute_uv=False)
    rotation_b_sv = np.linalg.svd(np.asarray(vb), compute_uv=False)
    translation_sv = np.linalg.svd(np.vstack(translation_lhs), compute_uv=False)
    park_rotation_sv = np.linalg.svd(np.asarray(vb).T @ np.asarray(va), compute_uv=False)
    require(rotation_a_sv[1] > rotation_a_sv[0] * 1e-7 and
            rotation_b_sv[1] > rotation_b_sv[0] * 1e-7,
            'fewer than two numerically independent rotation axes')
    require(translation_sv[-1] > translation_sv[0] * 1e-7, 'translation system rank deficient')
    require(park_rotation_sv[-1] > park_rotation_sv[0] * 1e-7, 'PARK rotation moment rank deficient')
    output.mkdir()
    invocation = dict(plan_sha256=sha(plan_path), inputs_sha256=sha(inputs_path),
                      authorization_sha256=sha(authorization_path), output=str(output.resolve()),
                      recorded_time_ns=time.time_ns(), scope='diagnostic_only_not_accepted_or_deployed')
    write_new(HERE / 'PARK_INVOCATION_CONSUMED.json', invocation)
    write_new(output / 'invocation.json', invocation)
    write_new(output / 'observability.json', dict(rotation_a_singular_values=rotation_a_sv.tolist(),
              rotation_b_singular_values=rotation_b_sv.tolist(), translation_singular_values=translation_sv.tolist(),
              park_rotation_moment_singular_values=park_rotation_sv.tolist(),
              relative_numerical_rank_tolerance=1e-7, training_ids=[r['logical_id'] for r, _, _ in train],
              note='Numerical availability, not physical accuracy or task acceptance.'))
    # Exactly one standard separable PARK invocation: no weights, starts or fallback.
    rot, trans = cv2.calibrateHandEye(
        [a[:3, :3] for _, a, _ in train], [a[:3, 3:4] for _, a, _ in train],
        [b[:3, :3] for _, _, b in train], [b[:3, 3:4] for _, _, b in train],
        method=cv2.CALIB_HAND_EYE_PARK)
    x = np.eye(4)
    x[:3, :3], x[:3, 3] = rot, np.asarray(trans).reshape(3)
    matrix_checked(np, x, 'X=T_tool_camera_link')
    write_new(output / 'candidate_frozen.json', dict(X_tool_camera_link=x.tolist(), fit_calls=1,
              method='OpenCV.CALIB_HAND_EYE_PARK', training_board_group=plan['training_board_group'],
              input_manifest_sha256=sha(inputs_path), plan_sha256=sha(plan_path),
              acceptance_eligible=False, scope='DIAGNOSTIC_NOT_ACCEPTED_OR_DEPLOYED'))
    print('FROZEN_PARK_CANDIDATE', output / 'candidate_frozen.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-once', action='store_true')
    parser.add_argument('--inputs', type=Path)
    parser.add_argument('--authorization', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not args.execute_once:
        print('PREPARED_ONLY: no solver call; explicit future authorization and sealed inputs required')
    else:
        require(all((args.inputs, args.authorization, args.output)), 'missing explicit bound arguments')
        platform.uname()  # Cache before blocking all subprocess routes.
        sys.addaudithook(offline_guard)
        run_once(args.inputs, args.authorization, args.output)
