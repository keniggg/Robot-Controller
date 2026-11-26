"""Finite reviewed-route orchestration; no command path other than original step."""
import datetime,hashlib,json,os,subprocess,sys
from pathlib import Path

root,previous,plan=map(Path,sys.argv[1:4]);stage=sys.argv[4]
assert stage in ('10','20','35')
candidate=Path(__file__).resolve().parent
m=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert root.parent==m and root.is_dir() and (root/'authorization.json').is_file()
assert subprocess.check_output(['findmnt','-n','-T',str(m),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
binding=json.loads((candidate/'source_binding.json').read_text())
for n,row in binding.items():
    assert sha(candidate/n)==row['candidate_sha256'],n
    assert sha(Path(row['original_path']))==row['original_sha256'],n
dest=root/('stage_'+stage);dest.mkdir()
for name in ('run_wide_stage.py','wide_route_rank.py'):
    (dest/name).write_bytes((candidate/name).read_bytes())
record={'stage':stage,'route':str(plan),'route_sha256':sha(plan),'start_previous':str(previous),'one_axis_words':22,'plane_floor_m':.02,'per_stage_maximum_steps':32,'steps':[],'completed':False,'sources':binding,'orchestrator_sha256':sha(Path(__file__)),'ranker_sha256':sha(candidate/'wide_route_rank.py')}
def save(name,data):
    with (dest/name).open('x') as f:json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False)
save('plan.json',record)
offline=os.environ.copy();offline['ROS_MASTER_URI']='http://127.0.0.1:1'
try:
    for i in range(1,33):
        if (root/'STOP').exists():raise RuntimeError('Operator pause marker present; no next command')
        rank=dest/f'choice_{i:02d}.json'
        cmd=['tools/with_local_realsense_sdk.sh','/usr/bin/python3','-B',str(candidate/'wide_route_rank.py'),str(previous),str(plan),str(rank),stage]
        with (dest/f'choice_{i:02d}.log').open('x') as log:
            rc=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,env=offline).returncode
        if rc:raise RuntimeError('Offline route choice stopped; exit '+str(rc))
        choice=json.loads(rank.read_text())
        print('stage',stage,'station-angle',round(choice['nominal_camera_angle_from_route_start_deg'],3),'max axis remaining',round(max(abs(v) for v in choice['remaining_deg']),3),flush=True)
        if choice['stage_reached']:
            record['completed']=True;record['last_step']=str(previous);break
        selected=choice['chosen']
        if selected is None:raise RuntimeError('No eligible next step')
        if (root/'STOP').exists():raise RuntimeError('Operator pause marker present; no next command')
        n=selected['joint'];motion=m/(root.name+f'_stage{stage}_s{i:02d}_j{n}')
        cmd=['tools/with_local_realsense_sdk.sh','/usr/bin/python3','-B',str(candidate/'wider_board_step.py'),'--out',str(motion),'--joint',str(n),'--words',str(selected['words']),'--previous',str(previous),'--execute']
        save(f'command_{i:02d}.json',{'cmd':cmd,'cwd':str(Path.cwd()),'offline_choice':str(rank)})
        print('stage',stage,'step',i,'joint',n,'words',selected['words'],flush=True)
        with (dest/f'command_{i:02d}.log').open('x') as log:
            rc=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT).returncode
        terminal=json.loads((motion/'terminal.json').read_text()) if (motion/'terminal.json').exists() else {}
        row={'ordinal':i,'joint':n,'path':str(motion),'exit_code':rc,'terminal':terminal}
        record['steps'].append(row);save(f'result_{i:02d}.json',row)
        if rc or terminal.get('status')!='completed' or terminal.get('commands_published')!=1 or not terminal.get('archive_writer',{}).get('archive_complete'):
            raise RuntimeError(terminal.get('reason','Original bounded step did not complete'))
        previous=motion;record['last_step']=str(previous)
        print('completed',stage,i,flush=True)
    else:raise RuntimeError('Finite stage command budget exhausted')
except BaseException as exc:
    record['stop']=str(exc);raise
finally:
    save('result.json',record)
    print(json.dumps({'stage':stage,'completed':record['completed'],'steps':len(record['steps']),'last_step':str(previous),'stop':record.get('stop'),'result':str(dest/'result.json')}),flush=True)
