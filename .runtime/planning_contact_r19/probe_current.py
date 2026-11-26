"""Run current bounded helper on authenticated saved r18 endpoint failures."""
from pathlib import Path
import json
import sys
import time
import resource
import numpy as np
from probe_domain import load, OUTPUT, W, sha, helper

sys.path.insert(0, str(W/'src/alicia_flexible_grasp_supervisor/tests'))
from test_contact_joint_placement import exact_same_branch_solution, fresh_endpoint_contract, fresh_contract_passes

index = int(sys.argv[2]) if len(sys.argv)>2 else 0
name = sys.argv[3] if len(sys.argv)>3 else 'current'
args, reference, receipt = load(index)
started, cpu = time.monotonic(), time.process_time()
proposal, audit = helper.contact_joint_placement(**args)
outcomes = None
if proposal is not None:
    joints = exact_same_branch_solution(args, proposal)
    outcomes = fresh_endpoint_contract(args, proposal, joints)
result = dict(schema=1, diagnostic_only=True, execution_authorized=False,
    path_verified=False, physical_grip_verified=False, input_receipt=reference,
    helper_sha256=sha(helper.__file__), script_sha256=sha(__file__),
    proposal=None if proposal is None else proposal.tolist(), audit=audit, fresh_endpoints=outcomes,
    fresh_endpoints_passed=None if outcomes is None else fresh_contract_passes(args,outcomes),
    resources=dict(wall_sec=time.monotonic()-started, cpu_sec=time.process_time()-cpu,
                   peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))
with (OUTPUT/('%s_%02d.json' % (name,index))).open('x') as stream:
    json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
    stream.write('\n')
print(json.dumps(dict(index=index,audit=audit,fresh_endpoints_passed=result['fresh_endpoints_passed'],resources=result['resources'])),flush=True)
