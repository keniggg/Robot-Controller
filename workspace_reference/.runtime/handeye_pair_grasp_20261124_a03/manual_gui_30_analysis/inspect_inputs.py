"""Read-only input audit. This script has no ROS connection."""
from pathlib import Path
import hashlib
import json
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import cv2

ROOT = Path('/home/zhuyupei/alicia_wa_full')
sys.path.insert(0, str(ROOT / '.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk, _axis_rotation

SOURCE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_gui_manual_collection_20261124_a01')
MODEL = ROOT / '.worktrees/protocol-v3-upgrade/.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def matrix(value):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(value['xyzw']).as_dcm()
    m[:3, 3] = value['xyz_m']
    return m


def fk_measured(chain, q):
    """Evaluate recorded measured joints, reporting limit exceedance separately."""
    m = np.eye(4)
    for origin, index, axis in chain:
        m = m @ origin
        if index is not None:
            m[:3, :3] = m[:3, :3] @ _axis_rotation(axis, q[index])
    return m


def angle(a, b):
    return float(np.linalg.norm(Rotation.from_dcm(a.T @ b).as_rotvec()))


def associate_camera(sample, frames):
    wanted = matrix(sample)
    target_q = np.asarray(sample['xyzw'])
    candidates = []
    ordered = sorted(frames, key=lambda row: row['stamp_ns'])
    for first, last in zip(ordered, ordered[1:]):
        t0, t1 = np.array(first['xyz_m']), np.array(last['xyz_m'])
        delta = t1 - t0
        alpha = float(np.clip(np.dot(wanted[:3, 3] - t0, delta) / np.dot(delta, delta), 0., 1.)) if np.dot(delta, delta) > 1e-24 else 0.
        q0, q1 = np.array(first['xyzw']), np.array(last['xyzw'])
        if q0 @ q1 < 0:
            q1 = -q1
        dot = np.clip(q0 @ q1, -1., 1.)
        theta = np.arccos(dot)
        if theta < 1e-10:
            quat = (1-alpha)*q0 + alpha*q1
        else:
            quat = (np.sin((1-alpha)*theta)*q0 + np.sin(alpha*theta)*q1)/np.sin(theta)
        quat /= np.linalg.norm(quat)
        trans_error = float(np.linalg.norm((1-alpha)*t0+alpha*t1-wanted[:3, 3]))
        rot_error = angle(Rotation.from_quat(quat).as_dcm(), wanted[:3, :3])
        score = trans_error/1e-8 + rot_error/1e-6
        candidates.append((score, first, last, alpha, trans_error, rot_error))
    score, first, last, alpha, terr, rerr = min(candidates, key=lambda row: row[0])
    inferred = int(round(first['stamp_ns']+alpha*(last['stamp_ns']-first['stamp_ns'])))
    return dict(bracketing_stamps_ns=[first['stamp_ns'], last['stamp_ns']], alpha=alpha,
                inferred_sample_stamp_ns=inferred, translation_residual_m=terr, rotation_residual_rad=rerr,
                reconstructed=terr<=1e-8 and rerr<=1e-6,
                timestamp_evidence='Inferred from stored transform interpolation; sampler service omitted raw capture header.')


def load():
    final = json.loads((SOURCE/'samples_0030.json').read_bytes())
    baseline = json.loads((SOURCE/'audit_baseline.json').read_bytes())
    assert len(final['samples']) == 30
    assert sha(MODEL) == baseline['robot_description_sha256']
    assert sha(Path(baseline['handeye_file_path'])) == baseline['handeye_file_sha256']
    fk = SerialUrdfFk(MODEL.read_text(), [f'Joint{i}' for i in range(1, 7)])
    rows = []
    for index, sample in enumerate(final['samples'], 1):
        path = SOURCE / f'samples_{index:04d}.json'
        log = json.loads(path.read_bytes())
        assert log['samples'] == final['samples'][:index]
        camera_association = associate_camera(sample['T_camera_board'], log['nearby_telemetry']['board_tf'])
        inferred_ns = camera_association['inferred_sample_stamp_ns']
        measured = log['nearby_telemetry']['sdk_measured']
        errors = [np.max(abs(fk_measured(fk.chain, item['q_rad'])-matrix(sample['T_base_tool']))) for item in measured]
        nearest = int(np.argmin(errors))
        q = np.array(measured[nearest]['q_rad'])
        before = [x for x in measured if inferred_ns-800_000_000 <= x['stamp_ns'] <= inferred_ns]
        times = sorted(x['stamp_ns'] for x in before)
        span = (max(times)-min(times))*1e-9 if times else 0.
        ptp = np.ptp([x['q_rad'] for x in before], axis=0) if before else np.full(6, np.inf)
        max_gap = max(np.diff(times))*1e-9 if len(times) > 1 else None
        after = min([abs(x['stamp_ns']-inferred_ns) for x in measured], default=10**20)*1e-9
        stationary = (len(before)>=6 and span>=.6 and max_gap<=.25 and
                      after<=.15 and np.max(ptp)<=np.radians(.15))
        quality = {item['source_stamp_ns']: item for item in log['nearby_telemetry']['quality']}
        corresponding = [quality.get(t) for t in camera_association['bracketing_stamps_ns']]
        quality_pass = all(x and x['pose_ok'] and x['charuco_count']>=35 and
            x['edge_clearance_px']>=20 and x['reprojection_rms_px'] is not None and
            0<=x['reprojection_rms_px']<=1.5 and not x['camera_model_error'] and
            x['camera_model_fingerprint']=='fd4e2b10ce052d87a4bf4feaa85000d19117a4a23bd5e9a270bfb3e7eb4e137d'
            for x in corresponding)
        limit_bad = [dict(joint=f'Joint{i+1}',value_deg=float(np.degrees(q[i])),
                    lower_deg=float(np.degrees(fk.limits[i, 0])),upper_deg=float(np.degrees(fk.limits[i, 1])))
                    for i in range(6) if q[i] < fk.limits[i, 0] or q[i] > fk.limits[i, 1]]
        rows.append(dict(index=index, source=str(path), source_sha256=sha(path), q_rad=q.tolist(),
            fk_maxabs_error=float(min(errors)), camera_association=camera_association,
            stationary_evidence=dict(samples=len(before),observed_span_sec=span,
                maximum_gap_sec=max_gap,nearest_feedback_sec=after,peak_to_peak_deg=np.degrees(ptp).tolist(),pass_gate=bool(stationary)),
            quality_at_bracket=corresponding, quality_pass=bool(quality_pass),
            measured_outside_model_limits=limit_bad,
            numerical_input_qualified=bool(min(errors)<1e-8 and camera_association['reconstructed'] and stationary and quality_pass)))
    return final, baseline, rows


def main():
    final, baseline, rows = load()
    q = np.array([r['q_rad'] for r in rows])
    B = [matrix(r['T_base_tool']) for r in final['samples']]
    C = [matrix(r['T_camera_board']) for r in final['samples']]
    rv = np.array([Rotation.from_dcm(a[:3,:3].T@b[:3,:3]).as_rotvec() for i,a in enumerate(B) for b in B[i+1:]])
    sv = np.linalg.svd(rv, compute_uv=False)
    report = dict(samples=rows, baseline=baseline, source_sha256=sha(SOURCE/'samples_0030.json'),
        q_axis_range_deg=np.degrees(np.array([q.min(0), q.max(0)]).T).tolist(),
        near_duplicate_pairs=[(i+1,j+1) for i in range(30) for j in range(i) if np.max(abs(q[i]-q[j]))<=np.radians(1.)],
        relative_rotation_excitation_singular_values=sv.tolist(),
        relative_rotation_excitation_condition=float(sv[0]/sv[-1]),
        camera_max_relative_translation_mm=max(float(np.linalg.norm((a@np.linalg.inv(b))[:3,3])*1000) for i,a in enumerate(C) for b in C[i+1:]),
        camera_max_relative_rotation_deg=max(float(np.degrees(angle(a[:3,:3], b[:3,:3]))) for i,a in enumerate(C) for b in C[i+1:]))
    out = Path(sys.argv[1])
    with out.open('x') as stream: json.dump(report,stream,indent=2,allow_nan=False)
    print('qualified', [r['index'] for r in rows if r['numerical_input_qualified']])
    print('not_qualified', [(r['index'],r['fk_maxabs_error'],r['camera_association'],r['stationary_evidence'],r['quality_pass']) for r in rows if not r['numerical_input_qualified']])
    print('outside limits',[(r['index'],r['measured_outside_model_limits']) for r in rows if r['measured_outside_model_limits']])
    print('span',report['camera_max_relative_translation_mm'],report['camera_max_relative_rotation_deg'],'rotation sv',sv)


if __name__ == '__main__':
    main()
