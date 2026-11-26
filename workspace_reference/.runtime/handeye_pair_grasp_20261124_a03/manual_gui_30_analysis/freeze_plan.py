from pathlib import Path
import hashlib,json
p=Path(__file__).resolve().parent
source=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_gui_manual_collection_20261124_a01')
audit=json.loads((p/'input_audit_verified.json').read_bytes())
assert len(audit['samples'])==30 and all(x['numerical_input_qualified'] for x in audit['samples'])
assert audit['near_duplicate_pairs']==[]
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
plan=dict(
 scope='Offline hand-eye comparison on 30 manually collected samples; fixed deployed kinematics. No deployment.',
 source_final=str(source/'samples_0030.json'),source_final_sha256=sha(source/'samples_0030.json'),
 audit=str(p/'input_audit_verified.json'),audit_sha256=sha(p/'input_audit_verified.json'),
 primary_algorithm='OpenCV/Tsai-Lenz as selected by existing GUI',
 primary_cv='Five deterministic folds by (index-1)%5; each held-out six against other 24. No near-duplicate joint poses <=1deg in this input.',
 folds=[dict(train=[i for i in range(1,31) if (i-1)%5!=f],test=[i for i in range(1,31) if (i-1)%5==f]) for f in range(5)],
 baseline='Currently loaded paired effective78 hand-eye with the exact same current URDF, recompute each training-set board reference.',
 metrics=dict(center='Euclidean board-center difference to that fold training-set mean, mm',
 rotation='SO(3) angle of board rotation to that fold training-set rotation mean, deg',
 plane='Maximum signed normal discrepancy at common nine board points to training reference, mm',
 pairwise='Maximum same-board center discrepancy among all samples, descriptive and not a holdout measure'),
 full_fit='Compute all 30 for candidate artifact; report in-fit scores separately from out-of-fold scores.',
 additional_methods='Park, Horaud, Andreff, Daniilidis numerical diagnostics; no selection based on test results.',
 sensitivity=dict(excluded_indices=[r['index'] for r in audit['samples'] if r['measured_outside_model_limits']],reason='Measured joint outside current URDF declared bounds; rerun fixed same formula on 27, same index modulo folds.'),
 timestamp_limit='Sampler service omitted raw sample stamps. Audit reconstructs optical interpolation and reports bracketing original nanosecond stamps.',
 assumptions=['Fixed unmoved board throughout collection, as requested to operator. No external board position metrology.',
 'This assesses geometric consistency, without claiming gripper TCP absolute positioning accuracy.'],
 inputs={str(source/f'samples_{i:04d}.json'):sha(source/f'samples_{i:04d}.json') for i in range(1,31)})
with (p/'FROZEN_PLAN.json').open('x') as f:json.dump(plan,f,indent=2,allow_nan=False)
print('frozen',sha(p/'FROZEN_PLAN.json'))
