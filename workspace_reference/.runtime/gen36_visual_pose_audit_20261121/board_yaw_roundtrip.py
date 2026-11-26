"""Run a finite board observation sequence with the original per-step verifier."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

root = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
store = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
record = store / 'gen36_board_resume_real_a03'
old = store / 'gen36_calibration_batch_20261121_c37_c48'
entry = Path('/tmp/gen36_calibration_wide_UtseSJdG/wider_board_step.py')
previous = store / 'gen36_board_a03_s14_j4'
sequence = [(1,22)]*3 + [(1,-22)]*3
bindings = json.loads((old/'plan.json').read_text())['source_sha256']
assert str(entry) in bindings

def save(path, value):
    with path.open('x') as out:
        json.dump(value, out, indent=2)

def verify_storage():
    assert subprocess.check_output(['findmnt','-no','UUID,FSTYPE','-T',str(store)], text=True).split() == ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
    st = os.statvfs(store)
    if st.f_bavail * st.f_frsize < 2*1024**3:
        raise RuntimeError('Insufficient space for the next measurement and closeout')

verify_storage()
save(record/'yaw_roundtrip_plan.json', dict(initial=str(previous),sequence=sequence,
     purpose='Compare J1 and J4 directed rotation axes in the same fixed-board frame. Measured initial configuration predicts about 48.940 deg deployed vs 57.744 deg predecessor; J2/J4 provides 90 deg control for both. Evaluate out and return for each model on actual q, RGB and depth if available. No fitting or deployment.',
     source_sha256=bindings,stop='First endpoint, feedback, scene, ownership or archive failure stops sequence; no automatic recovery.'))
for i,(joint,words) in enumerate(sequence,15):
    verify_storage()
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in bindings.items())
    prior = json.loads((previous/'terminal.json').read_text())
    assert prior['status']=='completed' and prior['commands_published']==1 and prior['archive_writer']['archive_complete']
    prefix='s%02d'%i
    target=store/('gen36_board_a03_'+prefix+'_j%d'%joint)
    assert not target.exists()
    command=[str(root/'tools/with_local_realsense_sdk.sh'),sys.executable,'-B',str(entry),'--out',str(target),'--execute','--joint',str(joint),'--words',str(words),'--previous',str(previous)]
    save(record/(prefix+'_command.json'),command)
    with (record/(prefix+'_stdout.log')).open('x') as stdout, (record/(prefix+'_stderr.log')).open('x') as stderr:
        code=subprocess.run(command,cwd=str(root),stdout=stdout,stderr=stderr).returncode
    save(record/(prefix+'_exit.json'),code)
    if code:
        print(prefix,'stopped, exit',code,flush=True)
        sys.exit(code)
    result=json.loads((target/'terminal.json').read_text())
    assert result['status']=='completed' and result['commands_published']==1 and result['archive_writer']['archive_complete']
    end=next(row for row in (json.loads(line) for line in (target/'events.jsonl').read_text().splitlines()) if row['event']=='settled')
    print(prefix,joint,end['actual_delta_deg'],flush=True)
    previous=target
