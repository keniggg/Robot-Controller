"""Export the actual Method B planning limits and exact four phase bindings."""
import csv,json,hashlib
from pathlib import Path
root=Path(__file__).resolve().parents[1]
p=root.parent/'SIM-VT-ROBUST-02_20261123T031125Z_069836/results/design_analytic_limits.csv'
phases=root.parent/'SIM-VT-ROBUST-05_20261123T073404Z_744712/segment_protocols/frozen_segment_parameters.json'
rows=[x for x in csv.DictReader(p.open()) if x['candidate']=='B']
axes=[]
for i in range(1,7):
    matches=[x for x in rows if int(x['joint'])==i]
    values={tuple(float(x[k]) for k in ['native_v_limit_rad_s','native_a_limit_rad_s2','research_jerk_limit_rad_s3']) for x in matches}
    assert len(values)==1
    axes.append(dict(joint='Joint'+str(i),units='rad',planning_v_max=next(iter(values))[0],planning_a_max=next(iter(values))[1],research_jerk_limit=next(iter(values))[2]))
for i in ['left_finger','right_finger']:
    axes.append(dict(joint=i,units='m',planning_v_max=None,planning_a_max=None,research_jerk_limit=None,reason='no qualified stand-alone bench first-integration envelope for this finger in the planning source'))
segments=[]
for x in json.loads(phases.read_bytes()):
    segments.append({k:x[k] for k in ['segment','first','last','first_s','last_s','dt_s','sha256_full_file','sha256_q8_LE_f64_rows']})
out=root/'configs'
out.mkdir(exist_ok=True)
with (out/'planning_limit_provenance.json').open('x') as f:
    json.dump(dict(axes=axes,method_b_segments=segments,sources={str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in [p,phases]},qualification='Planning limits belong to the predecessor path; actuator braking capability and acceptable bench commands require independent evidence.'),f,indent=2)
