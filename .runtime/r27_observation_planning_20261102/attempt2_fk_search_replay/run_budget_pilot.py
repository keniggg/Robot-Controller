"""Small declared one-worker pilot using the unchanged original kernel sandbox."""
import os
os.environ.update(PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
                  MKL_NUM_THREADS='1', NUMEXPR_NUM_THREADS='1')
import importlib.util
import json
from pathlib import Path
import sys
import time
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select
assert sys.flags.no_user_site and not sys.flags.optimize
storage = select('ssd')
out = storage.ros_log_root / 'integrated_regression/fk_search_replay_support_proof_pilot_r1'
binding = storage.validate(out, subtree=storage.ros_log_root)
assert not out.exists()
entry = W / '.runtime/verify_integrated_failure_repair.py'
spec = importlib.util.spec_from_file_location('_unchanged_support_pilot_runner', entry)
runner = importlib.util.module_from_spec(spec); spec.loader.exec_module(runner)
aliases = storage.maintenance_root / 'physical_source_admission_repair_r26_20261030/validation_inputs_r1'
runner.BASE = runner.RUN = aliases
runner.RUN_STORAGE, runner.RUN_STORAGE_BINDING = storage, binding
tests = ['src/alicia_grasp_modes/tests/test_reachable_observation_support_proof_budget.py',
         'src/alicia_grasp_modes/tests/test_gen8_endpoint_precompute_independent.py',
         'src/alicia_grasp_modes/tests/test_reachable_observation_direction_coverage.py']
declared, excluded = runner.scope()
assert set(tests) <= set(declared)
source = runner.source_manifest(declared)
canonical = {str((W / p).resolve()): value for p, value in source.items()}
out.mkdir()
runner.write(out / 'manifest.json', dict(source_sha256=source, canonical_source_sha256=canonical,
    test_files=tests, declared_test_files=declared, storage_binding=binding,
    complete_scope_requested=False, jobs=1, user_max_jobs=8,
    original_runner_sha256=runner.sha(entry), original_run_file_and_reconcile=True,
    resources=dict(affinity=len(os.sched_getaffinity(0)), load=os.getloadavg(),
        meminfo=Path('/proc/meminfo').read_text(), io_pressure=Path('/proc/pressure/io').read_text(),
        nice=os.getpriority(os.PRIO_PROCESS, 0))))
started = time.monotonic()
rows = []
for i, test in enumerate(tests):
    row = runner.run_file(i, test, out); rows.append(row)
    print(json.dumps(dict(file=test, exitcode=row['exitcode'], wall_sec=row['wall_sec'],
        collected=len(row['inventory']))), flush=True)
reconciliation = runner.reconcile(rows, source)
runner.write(out / 'result.json', dict(kind='small_scope_isolated_budget_pilot_only',
    original_runner_sha256=runner.sha(entry), storage_binding=binding, files=rows,
    reconciliation=reconciliation, wall_sec=time.monotonic()-started,
    complete_scope_requested=False, full_regression_claimed=False,
    manifest_sha256=runner.sha(out/'manifest.json'), production_sources_unchanged_during_pilot=all(
        runner.sha(W/p)==h for p,h in source.items()
        if p in ('src/alicia_grasp_modes/src/alicia_grasp_modes/reachable_observation_views.py', *tests))))
print(json.dumps(dict(output=str(out), result_sha256=runner.sha(out/'result.json'))), flush=True)
