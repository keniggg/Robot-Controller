"""One separately authorized real-time measurement using unchanged R5 sources."""
import importlib.util
import json
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.gpu_session_service import ROOT, launch, unit_info
from simulation_validation.render_wire_v2 import validate_renderer

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
plan_out = C / 'realtime_assessment_r1657'
out = C / 'realtime_history_r1657'
manifest = C / 'source_manifest_r1646.json'
inputs = C / 'render_states_r874/historical_inputs.json'
receipt = C / 'windows_review_receipt_r1235/receipt.json'
kit = C / 'windows_render_package_r1232/kit'
unit = 'simulation-render-data-r1657.service'
stop_helper = W / '.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
assert reference(inputs)['sha256'] == 'f2067b610129e4e64d507ec12d64f88aa5cdc72e97568dbbb3b5671af46c2bfe'
assert reference(stop_helper)['sha256'] == '779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
control_path = C / 'checkpoint/PAUSED.json'
authorization = reference(C/'continue_r1642/authorization.json')

def current_control():
    control = json.loads(control_path.read_bytes())
    assert control['user_paused'] is False and control['active_resume_authorization'] == authorization
    return control

current_control()
assert not out.exists() and not plan_out.exists()
for owner in ('simulation-observer32-full-r1650.service','simulation-observer32-load-r1652.service',
        'simulation-render-data-r1649.service'):
    state = unit_info(owner)
    assert state.get('ActiveState') in ('inactive','failed') and state.get('MainPID') == '0'
assert unit_info(unit).get('ActiveState') not in ('active', 'activating', 'deactivating')
for path, digest in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():
    assert reference(path)['sha256'] == digest, path
descriptor = json.loads((kit / 'render-kit.json').read_bytes())
review = json.loads(receipt.read_bytes())
assert review['reviewed'] is True and review['files'] == descriptor['files']
assert review['bundle_sha256'] == descriptor['bundle_sha256']
assert json.loads((C / 'render_states_r874/results.json').read_bytes())['all_passed']
storage, binding = _storage(out, 'ssd')
storage2, binding2 = _storage(plan_out, 'ssd')
plan_out.mkdir()
write_new(plan_out / 'criteria.json', dict(schema=1, created_utc_ns=time.time_ns(),
    user_request='先完成仿真时间下的补视至闭合链路，实时性能单独验收',
    standing_resume_authorization=authorization,
    scope='unchanged-code simulation-platform timing, separate from production and hardware qualification',
    maximum_new_history_sessions=1, maximum_new_frames=120, automatic_retry=False,
    source_manifest=reference(manifest), historical_inputs=reference(inputs),
    existing_full_task_performance=[reference(C / f'performance_r{n}/results.json') for n in (1585, 1652)],
    previous_history=reference(C / 'realtime_history_r1377/experiments/history/physics/history_results.json'),
    warm_indices=list(range(1, 120)), cold_indices=[0], percentile_method='numpy default linear',
    render_p95_target_sec=1 / 15, target_basis='existing 15Hz simulation capture period; not an original robot safety gate',
    unchanged_cold_wall_budget_sec=120., unchanged_warm_wall_budget_sec=2.,
    full_simulation_speed_target=1., simulation_speed_target_is_hardware_acceptance=False,
    gpu_inference_15hz_requirement=False, production_deadline_acceptance=False,
    startup_registration_watchdog_sec=55., isolated_wall_watchdog_sec=240.,
    session_lifetime_sec=360., unit_lifetime_sec=390.,
    hardware_connected=False, physical_steps=0, complete_task_trials=0, lift_tested=False,
    no_algorithm_or_parameter_changes=True, windows_source_changed=False,
    source_epochs_and_message_stamps_unchanged=True, storage_binding=binding2,
    resource_preflight=dict(cpu_affinity=sorted(os.sched_getaffinity(0)), load_average=os.getloadavg()),
    helper=reference(__file__)))
out.mkdir()
physics = out / 'experiments/history/physics'
physics.parent.mkdir(parents=True)
session = dict(schema=1, kind='isolated_windows_rgbd_render', purpose='historical_optical_qualification',
    session_id='render-' + uuid.uuid4().hex, cpu_fallback=False, physics_owner='Ubuntu',
    max_frames=120, lifetime_sec=360., physics_output=str(physics),
    worker_files=descriptor['files'], source_manifest=reference(manifest),
    historical_inputs=reference(inputs), prior_images_available=False, storage_binding=binding,
    windows_local_review_receipt=reference(receipt), automatic_task_launch=False,
    complete_task_trials=0, lift_tested=False, realtime_measurement_plan=reference(plan_out / 'criteria.json'))
write_new(out / 'session.json', session)
failure = None
measurement_complete = False
realtime_passed = None
began = time.monotonic()
try:
    command = ['/usr/bin/python3', '-B', '-m', 'simulation_validation.render_broker', 'run',
        '--session', str(out / 'session.json'), '--access', str(ROOT / 'access/access.json'),
        '--bundle', str(kit), '--output', str(out / 'broker'), '--http-phase-trace']
    write_new(out / 'startup_receipt.json', launch(unit, command, 390.))
    deadline = time.monotonic() + 55.
    while time.monotonic() < deadline:
        current_control()
        f = out / 'broker/worker_status.json'
        status = json.loads(f.read_bytes()) if f.exists() else {}
        if (status.get('status') == 'ready' and status.get('session_id') == session['session_id']
                and 0 <= time.monotonic_ns() - status.get('received_monotonic_ns', 0) < 6_000_000_000):
            break
        time.sleep(.5)
    else:
        raise RuntimeError('fresh R5 registration absent; no retry')
    reg_path = out / 'broker/worker_registration.json'
    reg = json.loads(reg_path.read_bytes())
    assert reg['files'] == descriptor['files']
    validate_renderer(reg['renderer'])
    write_new(out / 'actual_worker.json', dict(registration=reference(reg_path), status=status))
    print('Fresh reviewed R5 registered; measuring 120 fixed historical states; zero physics', flush=True)
    iso = run_isolated(physics, manifest,
        ['-m', 'simulation_validation.render_history', '--inputs', str(inputs),
         '--render-session', str(out / 'session.json')], cpus=[4, 5, 6, 7], timeout_sec=240)
    write_new(out / 'isolation_receipt.json', iso)
    assert iso['passed'], 'isolated measurement failed; original evidence retained'
    history = json.loads((physics / 'history_results.json').read_bytes())
    assert history['frames'] == 120 and history['ubuntu_physical_steps'] == 0
    assert history['all_state_bytes_unchanged'] and history['all_source_stamps_unchanged']
    assert history['sensor_contract_passed'] is True
    realtime_passed = history['realtime_15hz_target_passed']
    assert isinstance(realtime_passed, bool)
    assert history['realtime_target_sec']==1 / 15
    measurement_complete = True
except BaseException as exc:
    failure = dict(type=type(exc).__name__, message=str(exc))
finally:
    spec = importlib.util.spec_from_file_location('realtime_owned_stop', stop_helper)
    stop_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(stop_module)
    stop = stop_module.stop_render_owned(unit, out / 'session.json', out / 'broker', timeout_sec=8.)
    write_new(out / 'owned_stop.json', stop)
    result = dict(measurement_complete=measurement_complete, render_realtime_target_passed=realtime_passed,
        failure=failure, physical_steps=0, complete_task_trials=0, lift_tested=False,
        production_deadline_acceptance=False, hardware_acceptance=False,
        latest_phase_r1650_reference=reference(C/'runtime_review_r1651/results.json'),
        original_source_and_parameters_unchanged=True, wall_sec=time.monotonic() - began,
        owned_stop=reference(out / 'owned_stop.json'), cleanup_complete=stop['complete'],
        criteria=reference(plan_out / 'criteria.json'), helper=reference(__file__))
    write_new(out / 'results.json', result)
    storage.validate(out, expected=binding)
    storage2.validate(plan_out, expected=binding2)
    print(json.dumps(result, ensure_ascii=False), flush=True)
if failure:
    raise SystemExit(1)
