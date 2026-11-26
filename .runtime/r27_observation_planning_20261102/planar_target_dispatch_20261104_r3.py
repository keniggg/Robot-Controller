"""One newly aligned attempt through the original recorder and current Session."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B/'maintenance/r27_observation_planning_20261102'
P = M/'planar_target_attempt_20261104_r3'
R = M/'physical_static_contract_cache_manual_restart_20261104_r1'
S = B/'ros_log/full_latest_r28_static_contract_manual_20261104_r1'
sys.path.insert(0, str(W/'tools'))
from experiment_storage import select


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def read(reference):
    p = Path(reference['path'])
    assert ref(p) == reference
    return json.loads(p.read_bytes())


def main():
    assert __debug__ and sys.flags.no_user_site
    typed_ref = ref(S/'typed_acceptance_after_alignment_r1/physical_reference_startup_result.json')
    typed = read(typed_ref)
    # The supplemental post-manual-command diagnostic is not Session's
    # automatic-entry contract. Preserve its actual failure. The unmodified
    # Session permits only its own plan-bound pending observation bootstrap,
    # and must confirm actuation before full task motion.
    assert typed['passed'] is False
    assert 'typed/raw telemetry pending' in typed['error']
    assert typed['assets'] == ref(R/'startup_artifacts.json')
    assert typed['services_restarted'] is False and typed['motion_commands_sent'] is False
    accepted_ref = typed['native_acceptance']; accepted = read(accepted_ref)
    assert accepted_ref['path'] == str(S/'typed_acceptance_after_alignment_r1/result.json')
    contract = read(accepted['contract'])
    assert accepted['passed'] and accepted['all_configured_nodes_started']
    storage = select('ssd'); binding = storage.validate(P, expected=contract['storage'])
    os.environ.update(storage.environment(P/'attempt_operator_ros', session=S))
    instruction_ref = ref(P/'user_planar_alignment_instruction.json')
    instruction = read(instruction_ref)
    assert instruction['automatic_grasp_authorized'] is True and instruction['user_alignment_ready'] is True
    assert instruction['startup_contract'] == accepted['contract']
    assert instruction['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    assert read(ref(P/'missing_telemetry_readonly_r1.json'))['motion_commands_sent'] is False

    def save(path, value):
        storage.validate(path, expected=binding)
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
        with path.open('xb') as stream:
            stream.write(raw); stream.flush(); os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)

    save(P/'resource_targets.json', dict(schema=1,
        targets={name:{key:row[key] for key in ('pid', 'start_ticks', 'parent_pid')}
                 for name,row in accepted['nodes'].items()},
        evidence=dict(accepted_runtime=accepted_ref, supplemental_typed_diagnostic=typed_ref)))
    argv = [sys.executable, '-B', str(W/'tools/run_recorded_grasp.py'),
        '--storage-backend', 'ssd', '--root', str(B/'grasp_records'), '--duration', '600', '--',
        sys.executable, '-B', str(W/'tools/run_recorded_manual_grasp.py'),
        '--startup-acceptance', accepted_ref['path'], '--startup-acceptance-sha256', accepted_ref['sha256'],
        '--instruction', instruction_ref['path'], '--instruction-sha256', instruction_ref['sha256']]
    intent = save(P/'attempt_launch_intent.json', dict(recorded_ns=time.time_ns(), argv=argv,
        operator=ref(Path(__file__)), instruction=instruction_ref, supplemental_typed_diagnostic=typed_ref,
        native_acceptance=accepted_ref, storage_binding=binding, automatic_retry=False,
        supplemental_typed_diagnostic_passed=False,
        automatic_entry_policy='Original Session.validate_automatic_entry_snapshot, including its pending observation bootstrap eligibility and later task actuation confirmation; no mutation or replacement.',
        physical_grasp_verified=False, github_written=False))
    resources = S/'planar_target_actual_resources_20261104_r3'
    stop = P/'resource_sampler_stop.json'
    sampler_argv = [sys.executable, '-B', str(W/'tools/diagnostics/sample_bound_process_resources.py'),
        '--storage-backend', 'ssd', '--targets', str(P/'resource_targets.json'), '--output', str(resources),
        '--duration-sec', '900', '--interval-sec', '1', '--stop-file', str(stop)]
    sampler = wrapper = None
    result = dict(intent=intent, started_ns=time.time_ns(), automatic_retry=False, physical_grasp_verified=False)
    try:
        with (P/'resource_sampler.log').open('x') as log:
            sampler = subprocess.Popen(sampler_argv, cwd=W, stdout=log, stderr=subprocess.STDOUT)
        deadline = time.monotonic()+5.
        while not (resources/'manifest.json').exists() and sampler.poll() is None and time.monotonic()<deadline:
            time.sleep(.05)
        assert (resources/'manifest.json').is_file() and sampler.poll() is None
        assert read(typed_ref) == typed and read(instruction_ref) == instruction
        with (P/'recorded_wrapper.log').open('x') as log:
            wrapper = subprocess.Popen(argv, cwd=W, stdout=log, stderr=subprocess.STDOUT)
        dispatch = save(P/'attempt_dispatch.json', dict(intent=intent, dispatch_ns=time.time_ns(),
            wrapper_pid=wrapper.pid, sampler_pid=sampler.pid, resources=str(resources)))
        print(json.dumps(dict(dispatched=True, dispatch=dispatch), ensure_ascii=False), flush=True)
        result['wrapper_returncode'] = wrapper.wait()
    except BaseException as exc:
        result['error'] = repr(exc)
        raise
    finally:
        if sampler is not None and (wrapper is None or wrapper.poll() is not None):
            save(stop, dict(recorded_ns=time.time_ns(), reason='wrapper ended or dispatch did not occur'))
            result['sampler_returncode'] = sampler.wait(timeout=10.)
        elif sampler is not None:
            result.update(wrapper_still_running=True, wrapper_pid=wrapper.pid,
                sampler_retained_until_original_duration=True)
        result['finished_ns'] = time.time_ns()
        output = save(P/'attempt_wrapper_exit.json', result)
        print(json.dumps(dict(exit=output, wrapper_returncode=result.get('wrapper_returncode'),
            error=result.get('error')), ensure_ascii=False), flush=True)
    return result['wrapper_returncode']


if __name__ == '__main__':
    sys.exit(main())
