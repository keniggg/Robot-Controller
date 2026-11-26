"""Offline independent matrix review; no optimization, image or device I/O."""
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import numpy as np

ROOT = Path('/home/zhuyupei/alicia_wa_full')
FIT = ROOT / '.runtime/handeye_refit_resume_20261124_a01'
SRC = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')
OUT = ROOT / '.runtime/handeye_independent_review_20261124'
OUT.mkdir(exist_ok=False)

def read(p):
    return json.loads(p.read_text())

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def angle(r):
    s = np.linalg.norm(np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])) / 2
    return math.degrees(math.atan2(s, np.clip((np.trace(r)-1)/2, -1, 1)))

def distance_rotation(a, b):
    return angle(a.T @ b)

plan = read(FIT / 'FROZEN_PLAN.json')
obs = read(FIT / 'canonical_observations.json')
res = read(FIT / 'comparison_results.json')
candidate = read(FIT / 'candidate_frozen.json')
assert sha(FIT / 'candidate_frozen.json') == res['candidate_sha256']
assert sha(FIT / 'canonical_observations.json') == candidate['observations_sha256']
assert sha(FIT / 'FROZEN_PLAN.json') == candidate['plan_sha256']
assert candidate['fit_calls'] == 1
X0 = np.array(res['results']['deployed']['X_tool_camera_link'])
rows = []
for o in obs:
    source = read(SRC / o['station'] / 'station_frames.json')
    archived = next(x for x in source if x['stamp_ns'] == o['stamp_ns'])
    assert archived['q_rad'] == o['q_rad']
    assert archived['bracketing_joint_stamps'] == o['bracketing_joint_stamps']
    A = np.array(archived['T_base_camera']) @ np.linalg.inv(X0)
    C = np.array(o['T_camera_board'])
    Conline = np.array(o['online_T_camera_board'])
    a_radius = max(distance_rotation(A[:3,:3], (np.array(x['T_base_camera']) @ np.linalg.inv(X0))[:3,:3]) for x in source)
    c_radius = max(distance_rotation(Conline[:3,:3], np.array(x['T_camera_board'])[:3,:3]) for x in source)
    rows.append(dict(o=o, A=A, C=C, Conline=Conline, a_radius=a_radius, c_radius=c_radius))

center = np.array([.09, .0675, 0., 1.])
grid = np.array([[x, y, 0., 1.] for x in (0., .09, .18) for y in (0., .0675, .135)])
max_diff = 0.
recheck = {}
for name, values in res['results'].items():
    X = np.array(values['X_tool_camera_link'])
    np.testing.assert_allclose(X[:3,:3].T @ X[:3,:3], np.eye(3), atol=1e-12, rtol=0)
    assert abs(np.linalg.det(X[:3,:3])-1) < 1e-12
    transforms = [r['A'] @ X @ r['C'] for r in rows]
    train = [t for t,r in zip(transforms,rows) if r['o']['role'] == 'training']
    ref = np.eye(4)
    ref[:3,3] = np.mean([t[:3,3] for t in train], axis=0)
    # Independent SVD rotation mean, versus fit evaluator's quaternion eigenvector mean.
    u,s,vh = np.linalg.svd(np.sum([t[:3,:3] for t in train],axis=0))
    ref[:3,:3] = u @ np.diag([1,1,np.linalg.det(u @ vh)]) @ vh
    np.testing.assert_allclose(ref, values['training_reference_T_base_board'], atol=1e-12, rtol=0)
    got=[]
    for t,r,saved in zip(transforms,rows,values['per_station']):
        assert saved['station'] == r['o']['station']
        measured = dict(origin_error_mm=float(np.linalg.norm((t-ref)[:3,3])*1000),
            center_error_mm=float(np.linalg.norm((t@center-ref@center)[:3])*1000),
            max_abs_normal_mm=float(np.max(abs(((t@grid.T-ref@grid.T)[:3].T@ref[:3,2])*1000))),
            rotation_error_deg=distance_rotation(ref[:3,:3],t[:3,:3]))
        for key,val in measured.items():
            delta=abs(val-saved[key]);max_diff=max(max_diff,delta);assert delta < 1e-8
        got.append(dict(station=saved['station'], role=saved['role'], **measured))
    recheck[name]=got

pairs=[]
for i,j in itertools.combinations(range(len(rows)),2):
    a,b=rows[i],rows[j]
    robot=distance_rotation(a['A'][:3,:3],b['A'][:3,:3])
    visual=distance_rotation(a['C'][:3,:3],b['C'][:3,:3])
    online=distance_rotation(a['Conline'][:3,:3],b['Conline'][:3,:3])
    repeatability=a['a_radius']+b['a_radius']+a['c_radius']+b['c_radius']
    pairs.append(dict(station_i=a['o']['station'],station_j=b['o']['station'],
        stamp_i_ns=a['o']['stamp_ns'],stamp_j_ns=b['o']['stamp_ns'],
        robot_relative_angle_deg=robot,canonical_rgb_relative_angle_deg=visual,
        online_rgb_relative_angle_deg=online,canonical_signed_difference_deg=visual-robot,
        online_signed_difference_deg=online-robot,
        observed_static_repeatability_radius_sum_deg=repeatability,
        canonical_diff_beyond_static_repeatability_deg=max(0.,abs(visual-robot)-repeatability),
        online_diff_beyond_static_repeatability_deg=max(0.,abs(online-robot)-repeatability)))

with (OUT/'pairwise_rotation_invariant.csv').open('x') as f:
    w=csv.DictWriter(f,fieldnames=list(pairs[0]));w.writeheader();w.writerows(pairs)
order=sorted(pairs,key=lambda p:abs(p['canonical_signed_difference_deg']),reverse=True)
report=dict(scope='Independent no-refit matrix, identity and SO(3) invariant verification using archived files only',
    reviewed_source_hashes={str(FIT/n):sha(FIT/n) for n in ('FROZEN_PLAN.json','candidate_frozen.json','canonical_observations.json','comparison_results.json')},
    review_source_sha256=sha(Path(__file__)),exact_frame_and_joint_binding=True,
    independent_mean='SVD chordal SO(3) mean; evaluated against original quaternion eigenvector mean',
    maximum_metric_recalculation_difference=max_diff,
    roles={k:sum(r['o']['role']==k for r in rows) for k in sorted(set(r['o']['role'] for r in rows))},
    pair_count=len(pairs),worst_five_invariant_pairs=order[:5],
    first_to_last=next(p for p in pairs if p['station_i']==rows[0]['o']['station'] and p['station_j']==rows[-1]['o']['station']),
    observed_static_repeatability_caveat='Finite stationary samples only, using original online PnP and synchronized joints. Not absolute accuracy, not a confidence interval, not a bound on lens/systematic PnP, synchronization or kinematic error.',
    invariant='For fixed board Y=A_i X C_i, A_i^-1 A_j = X C_i C_j^-1 X^-1. Similar rotations have equal angles for every constant rigid X. Constant hand-eye cannot change this angle mismatch.',
    interpretation='Residual mismatch identifies inconsistency of the combined vision/joint-time/FK/rigidity model; it alone does not identify which subsystem is wrong. Nonzero mismatch does not prove every calibration is incapable of meeting task tolerances.',
    rechecked_per_station=recheck,physical_commands=0,calibration_deployed=False)
with (OUT/'independent_review.json').open('x') as f:json.dump(report,f,indent=2,ensure_ascii=False,allow_nan=False)
print(json.dumps({k:report[k] for k in ('maximum_metric_recalculation_difference','pair_count','first_to_last','worst_five_invariant_pairs')},ensure_ascii=False,indent=2))
