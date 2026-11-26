"""Dispatch one authorized attempt through the unchanged production wrapper."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
P = B/'maintenance/r27_observation_planning_20261102/planar_target_attempt_20261104_r2'
S = B/'ros_log/full_latest_r27_timing_manual_20261103_r1'
sys.path.insert(0, str(W/'tools'))
from experiment_storage import select

def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())

def read(reference):
    raw = Path(reference['path']).read_bytes()
    assert hashlib.sha256(raw).hexdigest() == reference['sha256']
    return json.loads(raw)

def main():
    assert __debug__ and sys.flags.no_user_site
    accepted_ref = dict(path=str(S/'planar_target_retry_acceptance_20261104_r2/result.json'),
        sha256='caa5c3e8dd2f35211eb51bdba302625bf1e292d25a59a8a263873ac71300e2cf')
    accepted = read(accepted_ref); contract = read(accepted['contract'])
    storage = select('ssd'); binding = storage.validate(P, expected=contract['storage'])
    typed_ref = ref(P/'typed_continuation_result.json'); typed = read(typed_ref)
    assert typed['passed'] is True and typed['typed_post_trajectory_contract_ready'] is True
    assert typed['native_acceptance'] == accepted_ref and typed['services_restarted'] is False
    assert 0 <= time.time_ns()-typed['finished_ns'] < 60_000_000_000
    instruction_ref = dict(path=str(P/'user_planar_alignment_instruction.json'),
        sha256='b0833e8d75fb3653c66bcb9873c67b985e592ad76ae057dade07c4203b00aeae')
    instruction = read(instruction_ref)
    assert instruction['automatic_grasp_authorized'] is True and instruction['user_alignment_ready'] is True
    assert instruction['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    assert not (P/'attempt_launch_intent.json').exists(), 'this attempt already dispatched or reserved'
    def save(path, value):
        storage.validate(path, expected=binding)
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
        with path.open('xb') as stream:
            stream.write(raw); stream.flush(); os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)
    bound_instruction = dict(instruction, original_user_instruction=instruction_ref,
        current_native_acceptance=accepted_ref, current_typed_continuation=typed_ref,
        bound_recorded_ns=time.time_ns(), same_runtime_instance=True, services_restarted=False)
    bound_ref = save(P/'attempt_bound_user_instruction.json', bound_instruction)
    argv = [sys.executable, '-B', str(W/'tools/run_recorded_grasp.py'), '--storage-backend', 'ssd',
        '--root', str(B/'grasp_records'), '--duration', '600', '--', sys.executable, '-B',
        str(W/'tools/run_recorded_manual_grasp.py'), '--startup-acceptance', accepted_ref['path'],
        '--startup-acceptance-sha256', accepted_ref['sha256'], '--instruction', bound_ref['path'],
        '--instruction-sha256', bound_ref['sha256']]
    intent = save(P/'attempt_launch_intent.json', dict(started_ns=time.time_ns(), argv=argv,
        operator=ref(Path(__file__)), user_instruction=bound_ref, native_acceptance=accepted_ref,
        typed_continuation=typed_ref, storage=binding, automatic_retry=False,
        production_code_changed=False, physical_grasp_verified=False))
    resources = S/'planar_target_actual_resources_20261104_r2'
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
        while not (resources/'manifest.json').exists() and sampler.poll() is None and time.monotonic() < deadline:
            time.sleep(.05)
        assert (resources/'manifest.json').is_file() and sampler.poll() is None, 'resource observer did not start'
        assert read(typed_ref) == typed
        assert 0 <= time.time_ns()-typed['finished_ns'] < 60_000_000_000
        with (P/'recorded_wrapper.log').open('x') as log:
            wrapper = subprocess.Popen(argv, cwd=W, stdout=log, stderr=subprocess.STDOUT)
        dispatch = save(P/'attempt_dispatch.json', dict(intent=intent, dispatch_ns=time.time_ns(),
            wrapper_pid=wrapper.pid, sampler_pid=sampler.pid, resources=str(resources), argv=argv))
        print(json.dumps(dict(dispatched=True, dispatch=dispatch), ensure_ascii=False), flush=True)
        result['wrapper_returncode'] = wrapper.wait()
    except BaseException as exc:
        result['error'] = repr(exc)
        raise
    finally:
        if sampler is not None and (wrapper is None or wrapper.poll() is not None):
            save(stop, dict(recorded_ns=time.time_ns(), reason='caller wrapper ended or dispatch did not occur'))
            result['sampler_returncode'] = sampler.wait(timeout=10.)
        elif sampler is not None:
            result.update(wrapper_still_running=True, wrapper_pid=wrapper.pid,
                sampler_retained_until_original_duration=True)
        result['finished_ns'] = time.time_ns()
        result_ref = save(P/'attempt_wrapper_exit.json', result)
        print(json.dumps(dict(exit=result_ref, wrapper_returncode=result.get('wrapper_returncode'),
            error=result.get('error')), ensure_ascii=False), flush=True)
    return result['wrapper_returncode']

if __name__ == '__main__':
    sys.exit(main())
