"""Isolated numerical scheduling diagnostics with the unchanged real 5 s clock."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  NUMEXPR_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import argparse
import copy
import hashlib
import json
from pathlib import Path
import resource
import socket
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102/attempt2_observation_failure'
I = M / 'fk_search_replay_source_r2'
parser = argparse.ArgumentParser()
parser.add_argument('--name', required=True)
parser.add_argument('--strategy', choices=['baseline', 'first16', 'first32', 'retain8',
    'retain16', 'retain32', 'centre50', 'centre100', 'gap4', 'historical_endpoint'], default='baseline')
args = parser.parse_args()
assert Path(args.name).name == args.name and args.name.startswith('fk_search_replay_')
O = M / args.name
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select
storage = select('ssd')
storage_binding = storage.validate(O)
assert not O.exists()
resources = dict(affinity=len(os.sched_getaffinity(0)), load_average=os.getloadavg(),
    memory=[x for x in Path('/proc/meminfo').read_text().splitlines()
            if x.startswith(('MemAvailable:', 'MemTotal:'))],
    io_pressure=Path('/proc/pressure/io').read_text(), nice=os.getpriority(os.PRIO_PROCESS, 0),
    workers=1, math_threads=1)

class OfflineSocket(socket.socket):
    def __new__(cls, *a, **kw):
        raise RuntimeError('No socket or ROS I/O in frozen numerical replay')

socket.socket = OfflineSocket
sys.path[:0] = [str(W / 'src/alicia_grasp_modes/src'),
               str(W / 'src/alicia_flexible_grasp_supervisor/src')]
import numpy as np
from alicia_grasp_modes import reachable_observation_views as views
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

meta = json.loads((I / 'source.json').read_text())
assert sha(I / 'source.npz') == meta['source_npz_sha256']
assert all(v['exact'] for v in meta['checks'].values())
assert meta['arrival_audit_exact']
with np.load(I / 'source.npz') as archive:
    arrays = {key: archive[key].copy() for key in archive.files}
source = copy.deepcopy(meta['source'])
source.update({k: arrays[k] for k in ('points_base', 'corners_base', 'center_base', 'tool_from_camera')})
source['arrival_projection'] = dict(audit=meta['arrival_audit'], **{
    k: arrays[k] for k in ('prism_base', 'rgb_valid', 'invalid_integral')})
source['base_from_tool'] = arrays['base_from_tool']
model = Path(meta['model_path'])
assert sha(model) == meta['model_sha256']
fk = SerialUrdfFk(model.read_text(), ['Joint%d' % i for i in range(1, 7)])
gripper_args = dict(meta['gripper'])
for key in ('finger_size_xyz_m', 'palm_size_xyz_m'):
    gripper_args[key] = np.array(gripper_args[key])
kwargs = dict(source=source, current_joint_positions=meta['current_joint_positions'], fk=fk,
    gripper=GripperGeometry(**gripper_args), opening_width_m=meta['opening_width_m'],
    gaps=meta['gaps'], depth_uncertainty_m=meta['depth_uncertainty_m'],
    side_depth_uncertainty_m=meta['side_depth_uncertainty_m'],
    joint_error_bounds_rad=meta['joint_error_bounds_rad'],
    endpoint_error_bounds_rad=meta['endpoint_error_bounds_rad'],
    predicted_gain_target_m=meta['predicted_gain_target_m'],
    max_directions=2, max_iterations=96, max_seconds=5., max_search_directions=6,
    proposal_image_reserve_px=4., clock=time.monotonic)
if args.strategy == 'gap4':
    kwargs['gaps'] = [meta['gaps'][4]]

path = Path(views.__file__)
original_text = path.read_text()
original_sha = sha(path)
raw = original_text
changes = []

def replace_once(before, after, description):
    global raw
    assert raw.count(before) == 1, (description, raw.count(before))
    raw = raw.replace(before, after, 1)
    changes.append(description)

first = {'first16': 16, 'first32': 32}.get(args.strategy)
if first:
    replace_once('first_pass_iterations = min(8, max_iterations)',
        'first_pass_iterations = min(%d, max_iterations)' % first,
        'Offline first-pass allocation %d; same 96 per direction and shared 5 s' % first)
if args.strategy in ('centre50', 'centre100'):
    fraction = {'centre50': .5, 'centre100': 1.}[args.strategy]
    replace_once('q0+.25*(np.mean(proposal_limits, axis=1)-q0)',
        'q0+%r*(np.mean(proposal_limits, axis=1)-q0)' % fraction,
        'Independent second-pass joint-range-centre interpolation fraction %r' % fraction)
    replace_once('joint_range_centre_seed_fraction=.25',
        'joint_range_centre_seed_fraction=%r' % fraction,
        'Report changed offline second-pass interpolation fraction')
if args.strategy in ('retain8', 'retain16', 'retain32'):
    replace_once('q0+.25*(np.mean(proposal_limits, axis=1)-q0) if centre_restart else',
        'numerical_seeds.get(seed_key, q0+.25*(np.mean(proposal_limits, axis=1)-q0)) if centre_restart else',
        'Retain the first-pass same-direction major endpoint instead of mandatory range-centre restart')
    replace_once("if continued_seed else 'joint_range_centre_interpolation' if centre_restart",
        "if continued_seed else 'retained_first_pass_same_direction_endpoint' if centre_restart",
        'Label the changed second-pass numerical seed accurately')
    continuation = {'retain16': 16, 'retain32': 32}.get(args.strategy)
    if continuation:
        replace_once("yield (1., direction, min(first_pass_iterations, iteration_budget[key]),",
            "yield (1., direction, min(%d, iteration_budget[key])," % continuation,
            'Keep first coverage at 8; subsequent same-direction calls allocate %d' % continuation)

admissions = []
wall0 = None

class AdmissionList(list):
    def __init__(self, clock, started):
        super().__init__()
        self.clock, self.started = clock, started

    def append(self, row):
        admissions.append(dict(shared_elapsed_sec=self.clock() - self.started,
            actual_elapsed_sec=time.monotonic() - wall0,
            gap_index=row['direction_gap_index'], q=row['q'],
            all_original_endpoint_ok=all(x['ok'] for x in row['endpoint_checks'].values()
                if isinstance(x, dict) and 'ok' in x), execution_authority=False))
        super().append(row)

replace_once('    candidates = []\n', '    candidates = _AdmissionList(clock, started)\n',
             'Append-only admission timing instrumentation; no constraint or clock changes')
ns = dict(views.__dict__, _AdmissionList=AdmissionList)
exec(compile(raw, str(path) + '<attempt2-offline-scheduling>', 'exec'), ns)
original_backend = views._backend
calls = []
old_endpoint_ref = None
old_q = None
if args.strategy == 'historical_endpoint':
    old_path = B / ('grasp_records/20261103T071544.996136Z_43e3869f5f654e71aadc84817e74c7c0/'
        'keyframes_audits/6f340f77435b77bc63023545b1d5e9c94653bb9a407f422d84f4c4bd8c292050.json')
    assert sha(old_path) == old_path.stem
    old = json.loads(old_path.read_text())
    old_q = old['selected']['observation_view']['proposal']['q']
    old_endpoint_ref = dict(path=str(old_path), sha256=sha(old_path), q=old_q,
                           role='Endpoint-only counterfactual, never a numerical seed or authority')

def backend():
    minimize = original_backend()  # Its actual first import remains inside the shared budget.

    def recorded(objective, seed, *pargs, **kw):
        row = dict(seed=np.asarray(seed).tolist(), allocation=kw['options']['maxiter'],
                   objective_count=0, inequality_count=0, objective_sec=0., inequality_sec=0.,
                   best_minimum_inequality=None, best_probe=None)
        calls.append(row)
        if old_q is not None:
            from scipy.optimize import OptimizeResult
            row['historical_endpoint_counterfactual_only'] = True
            return OptimizeResult(x=np.asarray(old_q), nit=1, success=False,
                message='Frozen historical q checked against current source; not a search result or seed')

        def wrap(function, label):
            def run(q):
                started = time.perf_counter()
                row[label + '_count'] += 1
                try:
                    value = function(q)
                    if label == 'inequality':
                        minimum = float(np.min(value))
                        if row['best_minimum_inequality'] is None or minimum > row['best_minimum_inequality']:
                            row['best_minimum_inequality'] = minimum
                            row['best_probe'] = np.asarray(q).tolist()
                        row['last_probe'] = np.asarray(q).tolist()
                        row['last_minimum_inequality'] = minimum
                        row['last_arrival_bounds_with_4px_reserve'] = np.asarray(value[-6:]).tolist()
                    return value
                finally:
                    row[label + '_sec'] += time.perf_counter() - started
            return run

        kw = dict(kw, constraints=[dict(c, fun=wrap(c['fun'], 'inequality')) for c in kw['constraints']])
        try:
            result = minimize(wrap(objective, 'objective'), seed, *pargs, **kw)
            row.update(returned_q=np.asarray(result.x).tolist(), nit=int(result.nit),
                       success=bool(result.success), message=str(result.message))
            return result
        except BaseException as exc:
            row['exit_exception'] = type(exc).__name__
            raise

    return recorded

ns['_backend'] = backend
generate = ns['generate_reachable_observation_views']
wall0, cpu0 = time.monotonic(), time.process_time()
rows, audit = generate(**kwargs)
wall, cpu = time.monotonic() - wall0, time.process_time() - cpu0
assert sha(path) == original_sha
assert audit['effective_gain_target_m'] == meta['effective_gain_target_m'] == .003
assert audit['max_seconds'] == 5. and audit['proposal_image_reserve_px'] == 4.

def plain(value):
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value

result = dict(schema=1, kind='attempt2_exact_consumed_input_fk_scheduling_diagnostic',
    strategy=args.strategy, storage_binding=storage_binding, resources_before=resources,
    input_metadata_sha256=sha(I / 'source.json'), input_arrays_sha256=sha(I / 'source.npz'),
    source_audit_path=meta['source_audit_path'], source_audit_sha256=meta['source_audit_sha256'],
    exact_consumed_source_arrays=True, all_13_original_input_hashes_exact=True,
    unused_scheduling_reference_exact=True, original_source_sha256=original_sha,
    diagnostic_source_sha256=hashlib.sha256(raw.encode()).hexdigest(), script_sha256=sha(__file__),
    derivation=changes, unchanged_source_bytes_after=True, actual_wall_sec=wall, process_cpu_sec=cpu,
    rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss, numpy_version=np.__version__,
    numpy_file=np.__file__, scipy_version=sys.modules['scipy'].__version__,
    scipy_file=sys.modules['scipy'].__file__, python=sys.executable, python_version=sys.version,
    python_no_user_site=os.environ.get('PYTHONNOUSERSITE'),
    clock_scale=1., original_physical_constraints_unchanged=True,
    original_5second_shared_budget=True, original_96_per_direction_iteration_budget=True,
    first_pass_8_preserved=args.strategy not in ('first16', 'first32'),
    single_omitted_direction_only=args.strategy == 'gap4', historical_endpoint=old_endpoint_ref,
    admissions=admissions, candidates=rows, audit=audit, solver_calls=calls,
    execution_authority=False, current_freshness_restored=False, complete_path_checked=False,
    ROS_imported='rospy' in sys.modules,
    limitations=['Numerical endpoint replay only: no live source, ROS, full robot collision, trajectory or execution authority.',
                 'All 13 captured input hashes and the complete arrival audit match the original; no live freshness is restored.',
                 'Cold numerical backend import is included in each separate-process 5 s search.',
                 'Per-probe timing instrumentation has finite overhead; measured wall times are not historical runtime reproduction.'])
storage.validate(O, expected=storage_binding)
O.mkdir(exist_ok=False)
(O / 'result.json').write_text(json.dumps(plain(result), indent=2, ensure_ascii=False, allow_nan=False) + '\n')
print(json.dumps(dict(output=str(O), strategy=args.strategy, candidates=len(rows),
    status=audit['status'], attempts=audit['tier_attempt_count'], wall=wall, cpu=cpu,
    admissions=admissions, result_sha256=sha(O / 'result.json')), ensure_ascii=False))
