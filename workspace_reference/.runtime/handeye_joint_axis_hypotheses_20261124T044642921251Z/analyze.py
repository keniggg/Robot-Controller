"""Pure file/matrix hypothesis audit; no parameter estimation or robot access."""
import ast
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path('/home/zhuyupei/alicia_wa_full')
W = ROOT / '.worktrees/protocol-v3-upgrade'
M = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
P = Path(__file__).resolve().parent
METRIC = W / '.runtime/audit_joint_metric_identifiability.py'
URDF = W / '.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
PARK = ROOT / '.runtime/handeye_park_preparation_20261124T035758092248Z'
ARM = M / 'gen5_camera_arm_parameters_review_20261122_a01/arm'
sources = {}


def bind(p, expected=None):
    p = Path(p)
    digest = hashlib.sha256(p.read_bytes()).hexdigest()
    if expected is not None and digest != expected:
        raise ValueError('changed source: ' + str(p))
    sources[str(p)] = digest
    return p


def read(p, expected=None):
    return json.loads(bind(p, expected).read_text())


def save(name, value):
    with (P / name).open('x') as f:
        json.dump(value, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write('\n')


def off(event, args):
    if event in ('socket.connect', 'socket.bind', 'socket.sendto', 'subprocess.Popen', 'os.system'):
        raise RuntimeError('OFFLINE_ONLY: ' + event)


sys.addaudithook(off)


def main():
    started = time.monotonic_ns()
    tree = ast.parse(bind(METRIC, '8e1d5b534d71d5f11d2c0599c0f76f0f24c58ab8ab7111906714f59d36a21524').read_text())
    names = {'matrix', 'from_matrix', 'rotation_mean', 'rotation', 'MetricFk'}
    nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
    assert {n.name for n in nodes} == names
    env = dict(np=np, math=math, ET=ET, hashlib=hashlib, Rotation=Rotation)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(METRIC), 'exec'), env)
    rotation, matrix, from_matrix = (env[n] for n in ('rotation', 'matrix', 'from_matrix'))
    text = bind(URDF, '7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0').read_text()
    fk = env['MetricFk'](text)
    source = read(PARK / 'solver_inputs.json', 'db6396b71242b40dacb1949368f81bcf1886da45187fd53fd7a4d98e7e18c823')
    xpark = np.asarray(read(PARK / 'result/candidate_frozen.json', 'a76a21a1e7a627d3efaf7441f44ee56a1663f5d0fd3274540417904ec58d458b')['X_tool_camera_link'])
    arm = read(ARM / 'report.json')
    bind(ARM / 'README.md')
    driver_checks = []
    for p, expected in arm['sources'].items():
        if p.endswith(('alicia_d_driver_node.cpp', 'sdk_position_codec.hpp', 'alicia_expanded_metric_candidate.urdf')):
            bind(p, expected)
            driver_checks.append(dict(path=p, archived_sha256=expected, current_sha256=sources[p], matches=True))
    bind(W / '.runtime/build_expanded_metric_candidate_model.py')
    rows = [r for r in source['records'] if r['status'] == 'available' and r['group'] == 'board_20261124']
    groups = {'park30': [r for r in rows if r['role'] == 'training'],
              'current37': rows,
              'roll10': [r for r in rows if r['logical_id'].startswith('roll/')],
              'second10': [r for r in rows if r['logical_id'].startswith('second_axis/')]}
    historical = []
    for i in range(1, 36):
        d = M / ('gen36_wide_board_20261121_c%02d' % i)
        t = read(d / 'terminal.json')
        assert t['status'] == 'completed' and t['archive_writer']['archive_complete']
        p = next(d.glob('*post_hold_geometry.json'))
        g = read(p)
        historical.append(dict(station=d.name, q_rad=g['accepted_positions_rad'][:6],
                               T_camera_board=g['T_camera_board'], group='historical_c01_c35'))
    groups['historical_c01_c35'] = historical
    first = read(next((M / 'gen36_wide_board_20261121_c01').glob('*post_hold_geometry.json')))
    xdeployed = np.asarray(first['T_tool_camera'])
    # The archived historical X is comparison only; it is not re-estimated.
    all_q = [np.asarray(r['q_rad']) for r in rows + historical]

    def pre_joints(q):
        out, a = {}, np.eye(4)
        for origin, index, axis in fk.chain:
            a = a @ origin
            if index is not None:
                out[index] = (a.copy(), a[:3, :3] @ axis)
                a[:3, :3] = a[:3, :3] @ rotation(axis, q[index])
        return out

    origin3 = next(origin for origin, idx, axis in fk.chain if idx == 2)
    v23 = origin3[:3, 3]
    delta = math.radians(1.)  # Fixed unit probe, never inferred from data.
    anti, same, equiv, axis_rows = [], [], [], []
    changed_fk = copy.deepcopy(fk)
    for origin, idx, axis in changed_fk.chain:
        if idx == 2:
            origin[:3, 3] = rotation([0., 0., 1.], delta) @ v23
    for q in all_q:
        joints = pre_joints(q)
        axis_rows.append(dict(dot23=float(joints[1][1] @ joints[2][1]),
                              cross23=float(np.linalg.norm(np.cross(joints[1][1], joints[2][1]))),
                              dot56=float(joints[4][1] @ joints[5][1])))
        a = fk(q)
        qp = q.copy(); qp[1] += delta; qp[2] -= delta
        ap = fk(qp)
        predicted = joints[1][0][:3, :3] @ rotation([0, 0, 1], q[1]) @ (rotation([0, 0, 1], delta) - np.eye(3)) @ v23
        anti.append(dict(rotation_deg=float(np.linalg.norm(from_matrix(a[:3,:3].T@ap[:3,:3]).as_rotvec())*180/np.pi),
                         translation_mm=float(np.linalg.norm(ap[:3,3]-a[:3,3])*1000),
                         formula_error_m=float(np.max(abs(ap[:3,3]-a[:3,3]-predicted)))))
        qp[2] += 2*delta
        same.append(float(np.linalg.norm(from_matrix(a[:3,:3].T@fk(qp)[:3,:3]).as_rotvec())*180/np.pi))
        equiv.append(float(np.max(abs(changed_fk(q)-ap))))

    def tail(q, after_index):
        out, active = np.eye(4), False
        for origin, idx, axis in fk.chain:
            if active:
                out = out @ origin
                if idx is not None:
                    out[:3,:3] = out[:3,:3] @ rotation(axis, q[idx])
            if idx == after_index:
                active = True
        return out

    def right_factor(q, index):
        a = fk(q); qp = q.copy(); qp[index] += delta
        h = np.linalg.inv(a) @ fk(qp)
        axis = next(axis for origin, idx, axis in fk.chain if idx == index)
        r = np.eye(4); r[:3,:3] = rotation(axis, delta)
        t = tail(q, index)
        formula = np.linalg.inv(t) @ r @ t
        return h, float(np.max(abs(h-formula)))

    gauge = {}
    for name, rr in groups.items():
        qs = [np.asarray(r['q_rad']) for r in rr]
        item = {'joint_min_deg':np.degrees(qs).min(0).tolist(), 'joint_max_deg':np.degrees(qs).max(0).tolist(),
                'joint_span_deg':np.ptp(np.degrees(qs),axis=0).tolist()}
        for index in (4,5):
            hs = [right_factor(q,index) for q in qs]
            h0 = hs[0][0]
            item['J%d_right_factor' % (index+1)] = dict(
                maximum_formula_matrix_error=max(v for _,v in hs),
                max_translation_change_from_first_mm=max(float(np.linalg.norm(h[:3,3]-h0[:3,3])*1000) for h,_ in hs),
                max_rotation_change_from_first_deg=max(float(np.linalg.norm(from_matrix(h0[:3,:3].T@h[:3,:3]).as_rotvec())*180/np.pi) for h,_ in hs),
                description='H=A(q)^-1 A(q+1deg at named joint); AX can stay identical with X_new=H^-1 X only if H is constant across the group.')
        shifts=[]
        for q in qs:
            qp=q.copy();qp[1]+=delta;qp[2]-=delta
            shifts.append((fk(qp)[:3,3]-fk(q)[:3,3])*1000)
        shifts=np.array(shifts)
        item['opposite23_shift_variation_mm_per_1deg_probe']=dict(max_from_first=float(np.linalg.norm(shifts-shifts[0],axis=1).max()),
                        max_centered=float(np.linalg.norm(shifts-shifts.mean(0),axis=1).max()),
                        pairwise_max=float(max(np.linalg.norm(a-b) for a in shifts for b in shifts)))
        gauge[name]=item

    def residual(rr,x,z):
        xx=x.copy();xx[:3,3]+=np.asarray(z[:3])*.001
        xx[:3,:3]=matrix(Rotation.from_rotvec(np.radians(z[3:6])))@x[:3,:3]
        transforms=[]
        for r in rr:
            q=np.asarray(r['q_rad']).copy();q+=np.radians(z[6:12])
            transforms.append(fk(q)@xx@np.asarray(r['T_camera_board']))
        transforms=np.array(transforms)
        mean_t=transforms[:,:3,3].mean(0)
        mean_r=env['rotation_mean'](from_matrix(transforms[:,:3,:3]))
        return np.array([np.r_[(t[:3,3]-mean_t)*1000,
                  (mean_r.inv()*from_matrix(t[:3,:3])).as_rotvec()/math.radians(.1)] for t in transforms]).ravel()

    def svd_info(j):
        u,s,v=np.linalg.svd(j,full_matrices=False)
        threshold=max(float(s[0])*1e-7,1e-6)
        return dict(singular_values=s.tolist(),rank=int(np.sum(s>threshold)),threshold=threshold)

    diagnostics={}
    for label,x in [('deployed',xdeployed),('frozen_PARK',xpark)]:
        diagnostics[label]={}
        for name,rr in groups.items():
            audits=[]
            for step in (.001,.003):
                j=np.column_stack([(residual(rr,x,np.eye(12)[i]*step)-residual(rr,x,-np.eye(12)[i]*step))/(2*step) for i in range(12)])
                jx=j[:,:6];h23=j[:,7]-j[:,8];h5=j[:,10];h6=j[:,11]
                u,s,v=np.linalg.svd(jx,full_matrices=False);threshold=max(float(s[0])*1e-7,1e-6);u=u[:,s>threshold]
                info={}
                for k,h in [('J2_plus_J3_minus',h23),('J5',h5),('J6',h6)]:
                    norm=float(np.linalg.norm(h));outside=float(np.linalg.norm(h-u@(u.T@h)))
                    info[k]=dict(column_norm=norm,outside_X_column_space_norm=outside,
                                 outside_fraction=outside/norm if norm>1e-6 else None,
                                 evidence='Only local design-column geometry. No residual projection, parameter estimate or fitting.')
                audits.append(dict(step_mm_or_deg=step, X_only=svd_info(jx),
                 X_plus_opposite23=svd_info(np.column_stack([jx,h23])),
                 X_plus_J5=svd_info(np.column_stack([jx,h5])),
                 X_plus_opposite23_plus_J5=svd_info(np.column_stack([jx,h23,h5])),
                 original_X_plus_q2_q3_q4_q5=svd_info(np.column_stack([jx,j[:,7:11]])),
                 original_plus_q6=svd_info(np.column_stack([jx,j[:,7:12]])),hypothesis_columns=info))
            diagnostics[label][name]=audits
    save('results.json',dict(scope='OFFLINE_ANALYTIC_AND_FINITE_DIFFERENCE_NO_FIT',
        model_j2_j3_axis=dict(dot_min=min(x['dot23'] for x in axis_rows),dot_max=max(x['dot23'] for x in axis_rows),
             max_cross_norm=max(x['cross23'] for x in axis_rows),axis_j5_j6_dot_range=[min(x['dot56'] for x in axis_rows),max(x['dot56'] for x in axis_rows)]),
        unit_probe=dict(delta_deg=1.,pose_count=len(all_q),link23_vector_m=v23.tolist(),link23_length_mm=float(np.linalg.norm(v23)*1000),
             opposite23_max_tool_rotation_deg=max(x['rotation_deg'] for x in anti),
             opposite23_displacement_mm_range=[min(x['translation_mm'] for x in anti),max(x['translation_mm'] for x in anti)],
             opposite23_max_analytic_formula_error_m=max(x['formula_error_m'] for x in anti),
             same_sign_max_tool_rotation_deg=max(same),same_sign_min_tool_rotation_deg=min(same),
             equivalent_rotated_link_vector_max_matrix_error=max(equiv),
             interpretation='Fixed 1-degree mathematical probe only; not an estimated hardware error.'),
        dataset_gauges=gauge,local_design_diagnostics=diagnostics,driver_mapping_hash_checks=driver_checks,
        fit_calls=0,physical_commands=0,ros_connections=0,wall_sec=(time.monotonic_ns()-started)/1e9))
    bind(__file__)
    save('source_hashes.json',sources)
    print('DONE_NO_FIT',P/'results.json')


if __name__=='__main__':
    main()
