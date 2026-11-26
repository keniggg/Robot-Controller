#!/usr/bin/env python3
"""Observe the existing instance; no mode changes or motion commands."""
import hashlib
import json
import os
from pathlib import Path
import sys
import time

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def load(path):
    module = type(sys)('_r27_' + path.stem)
    module.__file__ = str(path)
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module


def main():
    storage = select('ssd')
    root = storage.maintenance_root / 'r27_observation_planning_20261102'
    initial = json.loads((root / 'user_instruction_and_storage_binding.json').read_text())
    storage.validate(root, expected=initial['storage_binding'])
    destination = root / ('runtime_observation_' + str(time.time_ns()))
    destination.mkdir()
    session = Path(initial['running_session'])
    os.environ.update(storage.environment(destination / 'observer_ros', session=session))
    import rospy
    rospy.init_node('r27_current_runtime_readonly', anonymous=True, disable_rosout=True)
    stack = load(W / 'tools/full_stack_start.py')
    remote = load(W / '.runtime/verify_active_remote_readiness_20261020.py')
    binding_path = session / 'acceptance/remote_startup_binding.json'
    binding_hash = hashlib.sha256(binding_path.read_bytes()).hexdigest()
    binding = remote.load_binding(binding_path, binding_hash)
    result = dict(started_ns=time.time_ns(), storage_binding=initial['storage_binding'],
        observed_existing_instance=True, cold_check_performed=False,
        motion_commands_sent=False, mode_changes_sent=False)
    monitor = stack.Monitor(json.loads((session / 'startup_configuration.json').read_text()))
    try:
        result['remote_dependency'] = remote.evaluate(binding, destination)
        deadline = time.monotonic() + 12.
        while True:
            try:
                result['state'] = monitor.sample(json.loads((session / 'startup.json').read_text())['started_ns'])
                break
            except Exception:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.1)
        result['passed'] = result['remote_dependency']['passed'] is True
    except Exception as exc:
        result.update(passed=False, error=repr(exc))
    finally:
        monitor.close()
        storage.validate(destination, expected=initial['storage_binding'])
        result['finished_ns'] = time.time_ns()
        raw = (json.dumps(result, ensure_ascii=False, indent=2) + '\n').encode()
        (destination / 'result.json').write_bytes(raw)
        assert (destination / 'result.json').read_bytes() == raw
    print(json.dumps(dict(passed=result['passed'], destination=str(destination),
        state=result.get('state'), error=result.get('error'),
        remote_ready=result.get('remote_dependency', {}).get('dependency_ready')), ensure_ascii=False))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    sys.exit(main())
