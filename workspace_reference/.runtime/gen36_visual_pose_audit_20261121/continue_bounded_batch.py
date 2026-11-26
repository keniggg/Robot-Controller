"""Finite sequence of the existing checked one-hot calibration observations.

Every child starts with current scene/ownership/SDK evidence, checks all
original bounds, publishes at most one command, and independently confirms
the stationary feedback. Any failed/unclear result terminates this batch.
No retry, recovery, disable, grip, or grasp service.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--previous',required=True,type=Path)
p.add_argument('--corridor',required=True,type=Path)
p.add_argument('--out',required=True,type=Path)
p.add_argument('--start-index',required=True,type=int)
p.add_argument('--steps',required=True,type=int,choices=range(1,13))
p.add_argument('--j3-goal',required=True,type=float)
p.add_argument('--ranker',type=Path)
args=p.parse_args()
ROOT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
STORE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
SCRIPTS=Path('/tmp/gen36_calibration_wide_UtseSJdG')
assert args.out.parent==STORE and args.previous.parent==STORE
assert 0<args.j3_goal<=70
assert subprocess.check_output(['findmnt','-n','-T',str(STORE),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
args.out.mkdir()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
source_paths=[SCRIPTS/n for n in ('rank_calibration_step.py','wider_board_step.py','joint_contract.py')]
ranker=args.ranker or SCRIPTS/'rank_calibration_step.py'
if args.ranker:source_paths.append(ranker)
source_paths += [ROOT/'.runtime'/n for n in ('bounded_board_centering.py','bounded_motor_centering.py',
            'bounded_wrist_response_diagnostic.py','bounded_joint_response_diagnostic.py',
            'bootstrap_mixed_geometry.py','bounded_async_bag_writer.py','coupled_joint23_geometry.py',
            'diagnostic_failure_tail.py')]
binding={str(p):sha(p) for p in [*source_paths,args.corridor]}
for src in source_paths:
    (args.out/src.name).write_bytes(src.read_bytes())
(args.out/Path(__file__).name).write_bytes(Path(__file__).read_bytes())
plan=dict(previous=str(args.previous),corridor=str(args.corridor),max_commands=args.steps,
          j3_goal_deg=args.j3_goal,source_sha256=binding,
          commands='Only original wider_board_step.py --execute --joint <ranked> --words +/-22',
          failure='Stop at first child failure or missing closed evidence; no automatic retry',
          experiment_role='Trajectory collection, not calibration acceptance; model/config unchanged',
          interpretation='Success of small movements does not qualify full-pose FK accuracy.')
(args.out/'plan.json').write_text(json.dumps(plan,indent=2))
prev=args.previous
result=dict(status='running',completed_steps=[],stop_reason=None)
def execute(cmd,stem):
    with (args.out/(stem+'_stdout.log')).open('x') as out,(args.out/(stem+'_stderr.log')).open('x') as err:
        rc=subprocess.run(cmd,cwd=str(ROOT),stdout=out,stderr=err,check=False).returncode
    (args.out/(stem+'_exit_code.txt')).write_text(str(rc)+'\n')
    if rc:raise RuntimeError(stem+' returned '+str(rc))
try:
    for index in range(args.start_index,args.start_index+args.steps):
        assert all(sha(Path(path))==digest for path,digest in binding.items())
        terminal=json.loads((prev/'terminal.json').read_bytes())
        assert terminal['status']=='completed' and terminal['commands_published']==1
        assert terminal['archive_writer']['archive_complete']
        rank=args.out/('rank_c%02d.json'%index)
        execute([sys.executable,'-B',str(ranker),str(prev),str(args.corridor),str(rank)],'rank_c%02d'%index)
        d=json.loads(rank.read_bytes())
        if d['q_deg'][2]>=args.j3_goal:
            result.update(status='reached_batch_goal',stop_reason='J3 measured goal met');break
        option=d['preferred']
        if option is None:raise RuntimeError('no admissible freshly re-evaluated one-axis proposal')
        joint,words=option['joint'],option['words']
        assert joint in range(1,7) and words in (-22,22)
        target=STORE/('gen36_wide_board_20261121_c%02d'%index)
        assert not target.exists()
        cmd=[sys.executable,'-B',str(SCRIPTS/'wider_board_step.py'),'--out',str(target),'--execute',
             '--joint',str(joint),'--words',str(words),'--previous',str(prev)]
        print(json.dumps(dict(event='starting_bounded_step',index=index,joint=joint,words=words,
                              previous_j3_deg=d['q_deg'][2],target=str(target))),flush=True)
        (args.out/('c%02d_command.json'%index)).write_text(json.dumps(cmd,indent=2))
        execute(cmd,'c%02d'%index)
        t=json.loads((target/'terminal.json').read_bytes())
        assert t['status']=='completed' and t['commands_published']==1 and t['archive_writer']['archive_complete']
        events=[json.loads(l) for l in (target/'events.jsonl').read_text().splitlines()]
        settled=[r for r in events if r['event']=='settled'];assert len(settled)==1
        record=dict(index=index,directory=str(target),joint=joint,words=words,
                    actual_delta_deg=settled[0]['actual_delta_deg'],stationary=settled[0]['stationary'])
        result['completed_steps'].append(record)
        print(json.dumps(dict(event='completed_bounded_step',**record)),flush=True)
        prev=target
    else:result.update(status='batch_budget_completed',stop_reason='bounded batch command limit reached')
except BaseException as exc:
    result.update(status='stopped',stop_reason=repr(exc))
    raise
finally:
    result['last_completed_directory']=str(prev)
    with (args.out/'result.json').open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(dict(status=result['status'],reason=result['stop_reason'],last_completed=str(prev))),flush=True)
