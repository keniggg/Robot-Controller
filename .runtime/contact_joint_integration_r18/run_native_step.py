#!/usr/bin/python3
"""Invoke one reviewed native restart step with immutable receipts."""
from pathlib import Path
import hashlib,json,subprocess,sys,time
D=Path("/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/joint_contact_placement_r18")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def ref(p):return dict(path=str(p),sha256=sha(p))
phase=sys.argv[1]
assert phase in ('plan','start','accept','optional_unchanged_parameter_profile')
commands=D/'release_prepare/commands_draft.json'
assert sha(D/'release_prepare/manifest.json')=='2a12ad73b48efbf4ed2a7177af7d105220cf004e8ca1362d0ad7bc6a3065b91c'
assert sha(commands)=='be0d33bd7fcd5c8860e886f88ee04574ed4a5ad7e6c0d7bb3d3fcb37219affac'
command=json.loads(commands.read_bytes())[phase]
if phase=='plan':
    release=Path(command[command.index('--release')+1])
    command[command.index('--release-sha256')+1]=sha(release)
    request=Path(command[command.index('--request')+1])
    assert sha(request)==command[command.index('--request-sha256')+1]
elif phase in ('start','accept'):
    contract=Path(command[command.index('--contract')+1])
    command[command.index('--sha256')+1]=sha(contract)
assert not any(v.startswith('<') for v in command)
started=time.time_ns()
log=D/('native_'+phase+'_r18.log')
receipt=D/('native_'+phase+'_r18_receipt.json')
assert not receipt.exists()
with log.open('x') as output:
    run=subprocess.run(command,cwd="/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade",stdout=output,stderr=subprocess.STDOUT)
result=dict(step=phase,command=command,commands_source=ref(commands),wrapper=ref(Path(__file__)),
            started_ns=started,finished_ns=time.time_ns(),returncode=run.returncode,log=ref(log))
with receipt.open('x') as output:json.dump(result,output,ensure_ascii=False,indent=2);output.write('\n')
print(json.dumps(dict(step=phase,returncode=run.returncode,elapsed_sec=(result['finished_ns']-started)/1e9,receipt=ref(receipt)),ensure_ascii=False))
if run.returncode:print('\n'.join(log.read_text().splitlines()[-12:]))
raise SystemExit(run.returncode)

