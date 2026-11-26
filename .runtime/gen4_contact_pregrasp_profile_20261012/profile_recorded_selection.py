"""Offline exact archived endpoint selection; no ROS init, services or topics."""
from pathlib import Path
import hashlib
import json
import math
import platform
import sys
import time

import numpy as np
import scipy

from alicia_flexible_grasp.robot import held_pregrasp_selection as selection
from alicia_flexible_grasp.robot.stationary_following import ARM_NAMES, SerialUrdfFk

WORK = Path(__file__).resolve().parents[2]
NEW = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
audit_path = NEW / 'gen4_analysis/gate_audit_be836d57c1ba9b345e7a2925.json'
terminal_path = NEW / 'gen4_analysis/contact_pregrasp_terminal_be836d57c1ba9b345e7a2925.json'
model_path = WORK / '.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
precheck = json.loads(audit_path.read_text())['selected']['contact_height_window_search']['proposals'][0]['contact_sequence_precheck']
terminal = json.loads(terminal_path.read_text())
fk = SerialUrdfFk(model_path.read_text(), ARM_NAMES)
assert fk.model_sha256 == terminal['model_sha256'] == precheck['model_sha256']

result = dict(scope='offline_archived_exact_endpoint_selection', ros_io=False,
    execution_authorized=False, python=sys.version, numpy=np.__version__,
    scipy=scipy.__version__, platform=platform.platform(),
    hashes={str(p): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (Path(__file__), Path(selection.__file__), audit_path, terminal_path, model_path)},
    cases=[])
original_minimize = selection.minimize
for name, sample, old in (
        ('remote_exact', precheck['source_sample'], precheck['held_pregrasp_selection']),
        ('gateway_exact', terminal['source_sample'], terminal['selection'])):
    calls = dict(deadline=0, objective=0, constraints=0)
    solver_calls = []
    def deadline():
        calls['deadline'] += 1
    def instrumented_minimize(fun, *args, **kwargs):
        before = dict(calls)
        started = time.monotonic()
        def objective(x):
            calls['objective'] += 1
            return fun(x)
        old_constraints = kwargs.get('constraints', [])
        constraints = []
        for constraint in old_constraints:
            fn = constraint['fun']
            def checked_constraint(x, fn=fn):
                calls['constraints'] += 1
                return fn(x)
            constraints.append(dict(constraint, fun=checked_constraint))
        out = original_minimize(objective, *args, **dict(kwargs, constraints=constraints))
        solver_calls.append(dict(elapsed_sec=time.monotonic()-started,
            iterations=int(out.nit), nfev=int(out.nfev), njev=int(out.njev),
            success=bool(out.success), message=str(out.message),
            calls={k: calls[k]-before[k] for k in calls}))
        return out
    selection.minimize = instrumented_minimize
    started = time.monotonic()
    command, evidence = selection.select_held_pregrasp_endpoint(fk, sample,
        old['fixed_pregrasp_goal'], old['fixed_approach_goal'],
        old['original_nominal_command_rad'], position_tolerance_m=.010,
        orientation_tolerance_rad=math.radians(5), deadline_check=deadline)
    elapsed = time.monotonic()-started
    row = dict(case=name, elapsed_sec=elapsed, recorded_elapsed_sec=old['elapsed_sec'],
        callbacks=calls, solver_calls=solver_calls,
        same_selected_command_as_record=np.array_equal(command, old['selected_command_rad']),
        evidence=evidence)
    result['cases'].append(row)
    print(json.dumps({k:v for k,v in row.items() if k != 'evidence'}, ensure_ascii=False), flush=True)
selection.minimize = original_minimize
if len(sys.argv) > 1:
    output = Path(sys.argv[1])
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(dict(output=str(output), sha256=hashlib.sha256(output.read_bytes()).hexdigest())))
