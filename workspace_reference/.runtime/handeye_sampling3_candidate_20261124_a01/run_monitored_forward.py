"""Finite new forward-view batch; original per-step motion entry and guards."""
import ast
import base64
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

C = Path(__file__).resolve().parent
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
M = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
S = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')
PLANNER = Path('/tmp/gen5_next_step_planner_6lmmVM/plan_next.sh')
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p): return json.loads(p.read_bytes())
def dump(p,x):
    with p.open('x') as f: json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False)
assert Path.cwd()==W
assert subprocess.check_output(['findmnt','-n','-T',str(M),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
binding=read(C/'source_binding.json')
def verify_sources():
    for name,b in binding.items():
        assert sha(Path(b['original_path']))==b['original_sha256'],name
        assert sha(C/name)==b['candidate_sha256'],name
verify_sources()
assert sha(C/'source_binding.json')=='8d3924baccb00bfb5a348502dae2ffae51a3ee28c59c0501509ad5f99436bcce'
assert sha(PLANNER.parent/'source_binding.json')=='060a1ffe720b7f57b6f5b2a87e479c51645b1d859714553de5a82683d44124c7'
choice=next(x for x in read(Path('/tmp/gen5_after_second_gap_rank35.json'))['candidates'] if x['joint']==4)
assert choice['eligible'] and choice['words']==-22
root=M/('gen5_monitored_forward_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
root.mkdir(); (root/'sources').mkdir()
Path('/tmp/gen5_monitored_forward_path').write_text(str(root))
source_paths=list(C.glob('*.py'))+[C/'source_binding.json',PLANNER.parent/'source_binding.json']
for p in source_paths:
    name=p.name if p.parent==C else 'planner_'+p.name
    dest=root/'sources'/name
    with dest.open('xb') as f:f.write(p.read_bytes())
    assert sha(dest)==sha(p)
dump(root/'sources_sha256.json',{str(p):sha(p) for p in source_paths})
dump(root/'scope.json',dict(user_instruction='还是继续调整机械臂位姿大跨度视角进行误偏差排查',
    scope='New finite forward-view batch from independently reacquired current pose; first J4 -22, subsequent steps from completed actual stations only.',
    previous_failed_step=str(M/'gen5_wide_elbow_recenter_20261123T063007313432Z_s03_j3'),
    prior_failure_preserved=True, failed_target_replayed=False,
    static_observation=str(S/'fixed_board_passive_20261123T063252678718Z'),
    recovered_static_timing=str(M/'gen5_passive_driver_wait_20261123T064711129815Z'),
    previous_interruption_cause='unresolved; normal later timing does not establish a repair',
    max_commands=8,batch_wall_budget_sec=600,reserved_step_budget_sec=100,
    original_live_guards_unchanged=True,initial_station_hold_sec=20,post_step_hold_sec=20,
    minimum_plane_clearance_m=.02,physical_active_bound_deg=4.8,held_bound_deg=.4,reverse_bound_deg=.5,
    full_board_edge_px=20,minimum_board_depth_m=.12,nominal_goal_camera_deg=35,
    fail_stop='First planning, source, feedback, geometry, motion or archive error stops this batch; no retry, enable, disable, fault-clear, return or second batch.',
    first_offline_geometry=choice))
sys.path.insert(0,str(W/'.runtime'))
import verify_active_remote_readiness_20261020 as remote
capture=S/'fixed_board_passive_20261123T055623563217Z/capture_source.py'
tree=ast.parse(capture.read_text())
node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='fetch_health')
ns=dict(remote=remote,work=W,session=S,Path=Path,json=json,hashlib=hashlib,base64=base64)
exec(compile(ast.Module(body=[node],type_ignores=[]),str(capture), 'exec'),ns)
health=ns['fetch_health']();dump(root/'remote_readiness.json',health)
assert health['same_node_and_startup_session'] and health['health_protocol_matches'],'remote readiness'
monitor_cmd=['/usr/bin/python3','-B',str(C/'passive_batch_timing.py'),'--out',str(root/'monitor'),'--seconds','600','--stop-file',str(root/'MONITOR_STOP')]
dump(root/'monitor_command.json',dict(cmd=monitor_cmd))
mo=(root/'monitor_stdout.log').open('x');me=(root/'monitor_stderr.log').open('x')
monitor=subprocess.Popen(monitor_cmd,stdout=mo,stderr=me)
started=time.monotonic();steps=[];reason=None;previous=None;joint,words=4,-22
try:
    for number in range(1,9):
        if time.monotonic()-started>500:
            reason='FINITE_BATCH_BUDGET_RESERVED_NO_NEXT_STEP';break
        verify_sources()
        if number>1:
            plan_out=Path('/tmp')/(root.name+'_plan_%02d'%number)
            cmd=[str(PLANNER),'--step',str(previous),'--out',str(plan_out)]
            with (root/('plan_%02d.log'%number)).open('x') as log:
                planned=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
            proposal=read(plan_out/'proposal.json') if (plan_out/'proposal.json').exists() else None
            dump(root/('plan_%02d.json'%number),dict(command=cmd,raw_exit_code=planned.returncode,proposal=proposal))
            if planned.returncode or not proposal or proposal.get('status')!='OFFLINE_NEXT_STEP_GEOMETRY_PASSED':
                reason=(proposal or {}).get('reason','OFFLINE_PLANNING_NO_NEXT_STEP');break
            selected=proposal['next_single_axis_proposal'];joint,words=selected['joint'],selected['words']
            assert 1<=joint<=6 and words in (-22,22)
        output=M/(root.name+'_s%02d_j%d'%(number,joint))
        cmd=['tools/with_local_realsense_sdk.sh','/usr/bin/python3','-B',str(C/'wider_board_step.py'),
             '--out',str(output),'--joint',str(joint),'--words',str(words),'--execute']
        if previous is not None:cmd+=['--previous',str(previous)]
        dump(root/('command_%02d.json'%number),dict(cmd=cmd,cwd=str(W),previous_completed=str(previous) if previous else None))
        print(json.dumps(dict(step=number,joint=joint,words=words,output=str(output)),ensure_ascii=False),flush=True)
        with (root/('command_%02d.log'%number)).open('x') as log:
            completed=subprocess.run(cmd,cwd=str(W),stdout=log,stderr=subprocess.STDOUT)
        terminal=read(output/'terminal.json') if (output/'terminal.json').exists() else None
        record=dict(path=str(output),raw_exit_code=completed.returncode,terminal=terminal)
        steps.append(record);dump(root/('result_%02d.json'%number),record)
        print(json.dumps(record,ensure_ascii=False),flush=True)
        if completed.returncode or not terminal or terminal.get('status')!='completed' or terminal.get('commands_published')!=1 or not terminal.get('archive_writer',{}).get('archive_complete'):
            reason=(terminal or {}).get('reason','STEP_OR_ARCHIVE_FAILURE');break
        previous=output
except BaseException as exc:
    reason=type(exc).__name__+': '+str(exc)
    raise
finally:
    with (root/'MONITOR_STOP').open('x') as f:f.write('batch finished; stop subscriber-only monitor\n')
    try:monitor_code=monitor.wait(timeout=10)
    except subprocess.TimeoutExpired:monitor_code=None
    mo.close();me.close()
    dump(root/'result.json',dict(steps=steps,stop=reason or 'FINITE_EIGHT_STEP_LIMIT',last_completed=str(previous) if previous else None,
         monitor_exit_code=monitor_code,wall_seconds=time.monotonic()-started,automatic_retry=False))
    print('BATCH_END '+str(root)+' '+str(reason),flush=True)
