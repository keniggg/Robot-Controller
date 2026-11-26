"""Check original projection and pose-delta predicates on synthetic translated endpoints."""
from copy import deepcopy
import hashlib
import json
import numpy as np
from search_with_arrival import HERE, source, kw, fk
from alicia_grasp_modes.observation_arrival_projection import validate_arrival_projection
from alicia_grasp_modes.reachable_observation_views import generate_reachable_observation_views
import inspect

d = json.loads((HERE/'shift_with_support.json').read_text())
intrinsics=[source['camera'][k] for k in ('fx','fy','cx','cy')]
size=[source['camera'][k] for k in ('width','height')]
baseline=inspect.signature(generate_reachable_observation_views).parameters['minimum_view_baseline_m'].default
out=[]
for rec in d:
    expected=np.asarray(rec['translation_xyz_m'])
    frozen=source['arrival_projection']
    prism=frozen['prism_base'] + expected
    sha=lambda a:hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
    projected_input=dict(prism_base=prism,rgb_valid=frozen['rgb_valid'],invalid_integral=frozen['invalid_integral'],
        audit=dict(policy='synthetic_common_translation_no_acquisition',execution_authority=False,
        historical_source_stamp_ns=source['binding']['snapshot_stamp_ns'],
        translation_xyz_m=expected.tolist(),prism_sha256=sha(prism),rgb_valid_sha256=sha(frozen['rgb_valid']),
        invalid_integral_sha256=sha(frozen['invalid_integral'])))
    start=fk(np.array(rec['hypothetical_initial_joint_angles_rad']))
    candidates=[]
    for witness in rec['direction_results']:
        goal=fk(np.array(witness['q']))
        cam=goal@source['tool_from_camera']
        try:
            result=validate_arrival_projection(projected_input,cam,intrinsics,*size,
                                               **source['view_limits']['effective_visibility_limits'])
        except ValueError as exc:
            result=dict(ok=False,reason=str(exc))
        delta=float(np.linalg.norm(goal[:3,3]-start[:3,3]))
        passes=(result['ok'] and witness['original_gain']['ok'] and witness['original_arrival']['ok']
                and all(check['ok'] for check in witness['other_original_endpoint_gates'].values())
                and delta>=baseline)
        candidates.append(dict(gap=witness['gap'], checks_pass=passes, prism_check=result,
                               tool_position_delta_from_initial_ik_m=delta, minimum_view_baseline_m=baseline))
    out.append(dict(shift_mm=rec['shift_mm'], candidates=candidates))
(HERE/'shift_witnesses.json').write_text(json.dumps(out,indent=2))
for row in out:
    print(row['shift_mm'], [(c['gap'],c['checks_pass'],round(c['tool_position_delta_from_initial_ik_m'],4)) for c in row['candidates']])
