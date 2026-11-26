"""One passive load comparison; original candidate run without --execute."""
import datetime, hashlib, json, os, shutil, subprocess, time
from pathlib import Path

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/tmp/gen5_continuous_rgb2hz_iqFFwnRY/candidate')
OLD = Path('/tmp/gen5_wide_settle20.q46g_0z2')
M = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
def save(path, data):
    with path.open('x') as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
assert Path.cwd() == W
assert subprocess.check_output(['findmnt','-n','-T',str(M),'-o','UUID,FSTYPE'], text=True).split() == ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
assert shutil.disk_usage(M).free > 2*1024**3
binding = json.loads((C/'source_binding.json').read_text())
for name, spec in binding.items():
    assert sha(C/name) == spec['candidate_sha256'], name
    assert sha(Path(spec['original_path'])) == spec['original_sha256'], name
root = M/('gen5_reduced_archive_readonly_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
root.mkdir()
Path('/tmp/gen5_reduced_archive_readonly_path').write_text(str(root))
(root/'sources').mkdir()
for p in [Path(__file__), C/'source_binding.json', C/'bounded_board_centering.py', C/'bounded_wrist_response_diagnostic.py', C/'continuous_rgb_retention.py', C/'wider_board_step.py', OLD/'passive_thread_timing.py']:
    (root/'sources'/p.name).write_bytes(p.read_bytes())
save(root/'plan.json', dict(scope='Subscriber-only load test; no execute flag; no joint publisher, enable, disable or service mutation.',
    candidate=str(C), source_binding_sha256=sha(C/'source_binding.json'), monitor_seconds=60, passive_before_sec=10,
    selected_joint_for_geometry_only=6, selected_words=-22, prior_full_archive_reference=str(M/'gen5_readonly_recording_timing_20261123T063552166602Z'),
    limitation='Earlier full archive reference has a different static pose and time; this is not a randomized causal attribution.'))
monitor_command = ['/usr/bin/python3','-B',str(OLD/'passive_thread_timing.py'),'--out',str(root/'monitor'),'--seconds','60']
phases=[]
def phase(name): phases.append(dict(name=name,monotonic_ns=time.monotonic_ns(),wall_ns=time.time_ns()))
save(root/'monitor_command.json',monitor_command)
with (root/'monitor.log').open('x') as log:
    monitor=subprocess.Popen(monitor_command, stdout=log, stderr=subprocess.STDOUT)
    phase('monitor_spawned')
    time.sleep(10)
    out=M/(root.name+'_recording_only')
    command=['tools/with_local_realsense_sdk.sh','/usr/bin/python3','-B',str(C/'wider_board_step.py'),
        '--out',str(out),'--joint','6','--words','-22']
    save(root/'readonly_command.json',dict(cmd=command,cwd=str(W),execute=False))
    phase('readonly_recording_start')
    with (root/'readonly_recording.log').open('x') as runlog:
        result=subprocess.run(command, stdout=runlog, stderr=subprocess.STDOUT)
    phase('readonly_recording_end')
    code=monitor.wait(timeout=65)
    phase('monitor_finished')
terminal=json.loads((out/'terminal.json').read_text()) if (out/'terminal.json').exists() else None
retention=json.loads((out/'continuous_rgb_retention.json').read_text()) if (out/'continuous_rgb_retention.json').exists() else None
save(root/'results.json',dict(recording_exit_code=result.returncode, monitor_exit_code=code, terminal=terminal,
    retention=retention,phases=phases,motion_commands=0))
print(json.dumps(dict(root=str(root),recording_exit_code=result.returncode,monitor_exit_code=code,terminal=terminal,retention=retention), ensure_ascii=False))
