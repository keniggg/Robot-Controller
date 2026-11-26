"""After terminal manual return, close only this attempt's passive recorder."""
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
import time

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_bytes())
out = Path(plan['out'])
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
store = select('ssd', config_path=work / '.runtime/experiment_storage.json')
assert store.validate(out)['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
record = store.archive_root / '20261124T124118.317562Z_061f2a584bee447da09385055809b3ee'
assert not (out / 'attempt_terminal.json').exists()
attempt = json.loads((record / 'current_pair_attempt.json').read_bytes())
log = (record / 'runner.log').read_text(errors='replace')
assert attempt['runner_returncode'] == 3 and attempt['finished_ns'] > attempt['started_ns']
assert attempt['manual_return']['passed'] is True
assert attempt['manual_return']['outcome'] == 'restored_manual'
assert 'GRASP_START_CALL ' not in log
assert 'NO_FRESH_MODE_PREVIEW selection_changed=False terminal=PREVIEW_WAIT_EXPIRED' in log
assert 'CANDIDATE_COMPUTATION_STOP success=True' in log
ready = json.loads((record / 'recorder_ready.json').read_bytes())
assert ready['record_dir'] == str(record)
pid = int(ready['pid'])
process = Path('/proc') / str(pid)
closed = record / 'recorder_outcome.json'
method = 'already_closed'
if not closed.exists() and process.exists():
    argv = (process / 'cmdline').read_bytes().split(b'\0')
    group = (process / 'cgroup').read_text()
    unit = json.loads((out / 'grasp_dispatch.json').read_bytes())['unit']
    assert str(work / 'tools/record_grasp_keyframes_readonly.py').encode() in argv
    assert str(record).encode() in argv and '/' + unit + '.service' in group
    os.kill(pid, signal.SIGINT)
    method = 'SIGINT_only_to_verified_passive_recorder_after_finished_manual_return'
deadline = time.monotonic() + 25.
while time.monotonic() < deadline and not (closed.exists() and (record / 'command_result.json').exists()):
    time.sleep(.1)
assert closed.exists() and (record / 'command_result.json').exists(), 'recording close not confirmed'
outcome = json.loads(closed.read_bytes())
result = json.loads((record / 'command_result.json').read_bytes())
assert outcome['bag_closed'] is True and result['runner_finished'] is True
assert result['result'] == 'failure', 'preserve original result classification for review'
terminal = dict(record=str(record), selection=attempt['selection'],
    automatic_attempt_started=True, grasp_service_called=False,
    arm_motion_submitted=False, descent_or_closure_or_lift_executed=False,
    runner_returncode=3, terminal='PREVIEW_WAIT_EXPIRED',
    candidate_computation_stopped=True, manual_restored=True,
    bag_closed=True, passive_recording_close_method=method,
    original_recording_stop_reason=outcome.get('stop_reason'),
    source_landed_receipt=str(out / 'SOURCE_LANDED.json'),
    source_reload_receipt=str(out / 'RELOAD_COMPLETED.json'),
    known_limit='The new attempt did not reach execution or exercise patched manual cleanup',
    result_classification=result['result'])
with (out / 'attempt_terminal.json').open('x') as stream:
    json.dump(terminal, stream, ensure_ascii=False, indent=2)
print(json.dumps(terminal, ensure_ascii=False))
