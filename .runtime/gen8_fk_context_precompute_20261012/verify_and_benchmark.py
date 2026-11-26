#!/usr/bin/env python3
"""Read sealed GEN8 source; compare exact equations and unchanged-budget work."""
from copy import deepcopy
import hashlib
import importlib.util
import json
from pathlib import Path
import runpy
import statistics
import sys
import time
from types import SimpleNamespace

import numpy as np

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
for package in ('alicia_grasp_modes', 'alicia_flexible_grasp_supervisor'):
    sys.path.insert(0, str(WORK / 'src' / package / 'src'))
helper = runpy.run_path(str(WORK / '.runtime/gen8_fk_seed_experiments_20261012.py'))
original = helper['module']
import alicia_grasp_modes
candidate_root = STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes'
alicia_grasp_modes.__path__.insert(0, str(candidate_root))
from alicia_grasp_modes.observation_endpoint_precompute import PreparedEndpointSupportBound
spec = importlib.util.spec_from_file_location('alicia_grasp_modes.reachable_observation_views_precomputed', candidate_root / 'reachable_observation_views.py')
candidate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(candidate)
SESSION = helper['NEW']
OUT = SESSION / 'gen8_analysis/fk_context_precompute'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    assert Path('/media/zhuyupei/SanStand').is_mount()
    OUT.mkdir(exist_ok=False)
    args = helper['load']()
    fk = args['fk']
    normal = args['source']['geometry']['support_normal_base']
    offset = args['source']['geometry']['support_offset_m']
    constants = (fk, args['joint_error_bounds_rad'], normal, offset, args['gripper'], .05)
    prepared = PreparedEndpointSupportBound(*constants)
    generator = np.random.default_rng(20261012)
    samples = [np.asarray(args['current_joint_positions'])]
    samples.extend(generator.uniform(fk.limits[:, 0], fk.limits[:, 1], size=(128, len(fk.names))))
    for index in range(len(fk.names)):
        for limit in fk.limits[index]:
            q = samples[0].copy(); q[index] = limit; samples.append(q)
    exact = []
    for q in samples:
        before = original.observation_endpoint_support_bound(fk, q, *constants[1:])
        after = prepared(q)
        assert before == after, (q, before, after)
        exact.append(after)
    # Probe the original/candidate inequalities, retaining exact constraint
    # ordering and values. A controlled clock isolates equation equivalence,
    # separately from the real two-second benchmark below.
    def probes(module):
        backend = module._backend
        values = []
        def solver(objective, seed, **kwargs):
            assert kwargs['options'] == dict(maxiter=96, ftol=1e-10)
            constraint = kwargs['constraints'][0]['fun']
            current = []
            for q in samples[:24]:
                current.append((float(objective(q)), constraint(q).copy()))
            values.append(current)
            return SimpleNamespace(x=seed.copy(), nit=1, success=False, message='controlled exact-equivalence probes')
        module._backend = lambda: solver
        try:
            result = module.generate_reachable_observation_views(**args, clock=lambda: 0.)
        finally:
            module._backend = backend
        return values, result
    old_values, old_result = probes(original)
    new_values, new_result = probes(candidate)
    assert len(old_values) == len(new_values) > 0
    for old_attempt, new_attempt in zip(old_values, new_values):
        for (old_objective, old_constraint), (new_objective, new_constraint) in zip(old_attempt, new_attempt):
            assert old_objective == new_objective
            np.testing.assert_array_equal(old_constraint, new_constraint)
    assert old_result == new_result
    timings = {}
    for name, operation in (
        ('original_bound', lambda q: original.observation_endpoint_support_bound(fk, q, *constants[1:])),
        ('prepared_bound', prepared)):
        runs = []
        for _ in range(5):
            start = time.perf_counter()
            for q in samples: operation(q)
            runs.append(time.perf_counter()-start)
        timings[name] = dict(evaluations_per_run=len(samples), samples_sec=runs,
                            median_sec=statistics.median(runs))
    replay = []
    for repeat in range(3):
        for name, module in (('original', original), ('prepared', candidate)):
            started = time.perf_counter()
            rows, report = module.generate_reachable_observation_views(**args)
            elapsed = time.perf_counter()-started
            replay.append(dict(repeat=repeat, version=name, elapsed_sec=elapsed,
                candidate_count=len(rows), audit=report, candidates=rows))
            print(json.dumps(dict(repeat=repeat,version=name,elapsed_sec=elapsed,
                candidates=len(rows),status=report['status'])), flush=True)
    report = dict(schema=1, passed=True, installed=False, real_ros_calls=False,
        source_inputs={str(helper['INPUT']/name):sha(helper['INPUT']/name) for name in ('source.json','source.npz')},
        baseline_source={str(original.__file__):sha(original.__file__)},
        candidate_source={str(candidate_root/name):sha(candidate_root/name) for name in
            ('observation_endpoint_precompute.py','reachable_observation_views.py')},
        helper_bound_equal_dict_count=len(samples), constraint_attempts=len(old_values),
        constraints_per_attempt=len(old_values[0]), constraint_values_bit_exact=True,
        objective_values_exact=True, controlled_probe_outputs_exact=True,
        timing=timings, unchanged_real_two_second_replays=replay,
        full_path_checked=False, original_final_endpoint_bound_retained=True,
        budget_includes_preparation=True, samples_or_iterations_removed=0,
        limitations=['Controlled-clock probes establish equation equality only; all performance replays retain original 2-second budget and 96 maxiter.',
            'Microbenchmarks are offline machine observations and do not guarantee timing under camera/ROS load.',
            'Endpoint proposals require unchanged full path, current source and measured arrival checks before execution.'])
    (OUT/'result.json').write_text(json.dumps(report,indent=2,sort_keys=True)+'\n')
    print(json.dumps(dict(passed=True,result=str(OUT/'result.json'),sha256=sha(OUT/'result.json'),timing=timings),indent=2))


if __name__ == '__main__':
    main()
