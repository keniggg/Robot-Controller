"""Same-branch frozen-input IK/quantization verification; never execution."""
import json
from pathlib import Path
import sys
import time
import numpy as np
from probe_domain import load, OUTPUT, W, sha

sys.path.insert(0, str(W/'src/alicia_flexible_grasp_supervisor/tests'))
from test_contact_joint_placement import exact_same_branch_solution, fresh_endpoint_contract, fresh_contract_passes
from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix

index = int(sys.argv[2]) if len(sys.argv) > 2 else 0
args, reference, receipt = load(index)
domain = json.loads((OUTPUT/('domain_%02d.json' % index)).read_bytes())
best = domain['all_starts'][0]
proposal = pose_matrix(args['goal_pose'])
proposal[:3, 3] += np.asarray(best['delta_mm'])/1000.
started, cpu = time.monotonic(), time.process_time()
joints = exact_same_branch_solution(args, proposal)
outcomes = fresh_endpoint_contract(args, proposal, joints)
result = dict(schema=1, diagnostic_only=True, execution_authorized=False,
    path_verified=False, physical_grip_verified=False, input_receipt=reference,
    script_sha256=sha(__file__), domain_sha256=sha(OUTPUT/('domain_%02d.json' % index)),
    proposal=proposal.tolist(), joints=joints.tolist(), outcomes=outcomes,
    passed=fresh_contract_passes(args, outcomes),
    resources=dict(wall_sec=time.monotonic()-started, cpu_sec=time.process_time()-cpu))
path = OUTPUT/('fresh_endpoint_%02d.json' % index)
with path.open('x') as stream:
    json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
    stream.write('\n')
print(json.dumps(dict(passed=result['passed'], resources=result['resources'],
    collisions={key:[(row['body'],row['collision']) for row in outcome['endpoints']]
        for key,outcome in outcomes.items()},
    heights={key:outcome['height']['ok'] for key,outcome in outcomes.items() if 'height' in outcome})))
