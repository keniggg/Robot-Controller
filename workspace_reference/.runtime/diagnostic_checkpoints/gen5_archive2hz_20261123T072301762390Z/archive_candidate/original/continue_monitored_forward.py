"""Continue only from a completed measured station; finite, monitored, fail-stop."""
import argparse, ast, base64, datetime, hashlib, json, subprocess, sys, time
from pathlib import Path

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--previous',type=Path,required=True)
args=parser.parse_args()
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=Path(__file__).resolve().parent
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
S=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')
P=Path('/tmp/gen5_next_step_joint_goal_h647o0m5')
read=lambda p:json.loads(p.read_bytes())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def dump(p,x):
    with p.open('x') as f:json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False)
assert Path.cwd()==W
assert args.previous.resolve()==args.previous and args.previous.parent==M
old=read(args.previous/'terminal.json')
assert old['status']=='completed' and old['commands_published']==1 and old['archive_writer']['archive_complete']
assert subprocess.check_output(['findmnt','-n','-T',str(M),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
assert sha(P/'plan_next.py')=='5151c6821b05f2516b3940232c6369a36deb57c881671e7ccd8108ab8e1febf0'
assert sha(P/'offline_geometry.py')=='5b56fa1cfa981837dd993659f45c02de4113388bce3ce58562904cb39a058120'
bindings=read(C/'source_binding.json')
def verify_sources():
    for name,v in bindings.items():
        assert sha(Path(v['original_path']))==v['original_sha256'],name
        assert sha(C/name)==v['candidate_sha256'],name
verify_sources()
root=M/('gen5_wide_joint_goal_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
root.mkdir();(root/'sources').mkdir()
Path('/tmp/gen5_wide_joint_goal_path').write_text(str(root))
for p in [Path(__file__),C/'source_binding.json',C/'passive_batch_timing.py',P/'plan_next.py',P/'offline_geometry.py',P/'source_binding.json']:
    name=('planner_' if p.parent==P else '')+p.name
    q=root/'sources'/name
    with q.open('xb') as f:f.write(p.read_bytes())
    assert sha(q)==sha(p)
dump(root/'source_binding.json',dict(original_motion_sources=bindings,planner={str(p):sha(p) for p in [P/'plan_next.py',P/'offline_geometry.py',P/'source_binding.json']},supervisor_sha256=sha(Path(__file__))))
dump(root/'scope.json',dict(user_instruction='还是继续调整机械臂位姿大跨度视角进行误偏差排查',
    previous_completed_station=str(args.previous),max_commands=8,wall_budget_sec=600,reserve_per_step_sec=100,
    goal='Original frozen approx 35-degree viewpoint joint goal with original per-axis 1.4-degree waypoint tolerance. No additional narrow camera-angle or J3 window.',
    goal_filter_revision='Remove extra offline angle/J3 eligibility windows only. No original geometry, feedback, speed, timing or hardware guards changed.',
    per_step='Recompute from completed measured station; original live proof and MoveIt before each 22-word command; twenty second post-step hold.',
    fail_stop='First planning, source, guard, motion or archive failure stops remaining commands without retry, state override, enable, disable or return.',
    unresolved_interruption='Earlier failures remain unchanged; later normal timing is not a root-cause repair.',
    original_plane_floor_m=.02,active_response_deg=4.8,held_response_deg=.4,reverse_deg=.5,board_edge_px=20,board_depth_m=.12))
sys.path.insert(0,str(W/'.runtime'))
import verify_active_remote_readiness_20261020 as remote
capture=S/'fixed_board_passive_20261123T055623563217Z/capture_source.py'
node=next(x for x in ast.parse(capture.read_text()).body if isinstance(x,ast.FunctionDef) and x.name=='fetch_health')
ns=dict(remote=remote,work=W,session=S,Path=Path,json=json,hashlib=hashlib,base64=base64)
exec(compile(ast.Module(body=[node],type_ignores=[]),str(capture),'exec'),ns)
health=ns['fetch_health']();dump(root/'remote_readiness.json',health)
assert health['same_node_and_startup_session'] and health['health_protocol_matches']
monitor_cmd=['/usr/bin/python3','-B',str(C/'passive_batch_timing.py'),'--out',str(root/'monitor'),'--seconds','600','--stop-file',str(root/'MONITOR_STOP')]
dump(root/'monitor_command.json',dict(cmd=monitor_cmd))
mo=(root/'monitor_stdout.log').open('x');me=(root/'monitor_stderr.log').open('x')
monitor=subprocess.Popen(monitor_cmd,stdout=mo,stderr=me)
previous=args.previous;records=[];reason=None;started=time.monotonic()
try:
    for index in range(1,9):
        if time.monotonic()-started>500:
            reason='FINITE_BUDGET_RESERVED_NO_NEXT_STEP';break
        verify_sources()
        plan_out=Path('/tmp')/(root.name+'_plan_%02d'%index)
        plan_cmd=[str(P/'plan_next.sh'),'--step',str(previous),'--out',str(plan_out)]
        with (root/('plan_%02d.log'%index)).open('x') as log:
            planned=subprocess.run(plan_cmd,stdout=log,stderr=subprocess.STDOUT)
        proposal=read(plan_out/'proposal.json') if (plan_out/'proposal.json').exists() else None
        dump(root/('plan_%02d.json'%index),dict(command=plan_cmd,raw_exit_code=planned.returncode,proposal=proposal))
        if planned.returncode or not proposal:
            reason=(proposal or {}).get('reason','PLANNER_FAILED_NO_PROPOSAL');break
        if proposal['status']=='NOMINAL_GOAL_ALREADY_REACHED_NO_COMMAND':
            reason='ORIGINAL_JOINT_WAYPOINT_REACHED_IN_MEASURED_ARCHIVE';break
        assert proposal['status']=='OFFLINE_NEXT_STEP_GEOMETRY_PASSED'
        step=proposal['next_single_axis_proposal'];joint,words=step['joint'],step['words']
        assert 1<=joint<=6 and words in (-22,22)
        output=M/(root.name+'_s%02d_j%d'%(index,joint))
        cmd=['tools/with_local_realsense_sdk.sh','/usr/bin/python3','-B',str(C/'wider_board_step.py'),
             '--out',str(output),'--joint',str(joint),'--words',str(words),'--previous',str(previous),'--execute']
        dump(root/('command_%02d.json'%index),dict(cmd=cmd,cwd=str(W),previous_completed=str(previous)))
        print(json.dumps(dict(step=index,joint=joint,words=words,path=str(output)),ensure_ascii=False),flush=True)
        with (root/('command_%02d.log'%index)).open('x') as log:
            result=subprocess.run(cmd,cwd=str(W),stdout=log,stderr=subprocess.STDOUT)
        terminal=read(output/'terminal.json') if (output/'terminal.json').exists() else None
        record=dict(path=str(output),raw_exit_code=result.returncode,terminal=terminal)
        records.append(record);dump(root/('result_%02d.json'%index),record)
        print(json.dumps(record,ensure_ascii=False),flush=True)
        if result.returncode or not terminal or terminal.get('status')!='completed' or terminal.get('commands_published')!=1 or not terminal.get('archive_writer',{}).get('archive_complete'):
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
    dump(root/'result.json',dict(steps=records,stop=reason or 'FINITE_EIGHT_STEP_LIMIT',last_completed=str(previous),
         monitor_exit_code=monitor_code,wall_seconds=time.monotonic()-started,automatic_retry=False))
    print('BATCH_END '+str(root)+' '+str(reason),flush=True)
