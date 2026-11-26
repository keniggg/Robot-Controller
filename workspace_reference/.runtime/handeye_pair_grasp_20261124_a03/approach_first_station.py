"""Advance toward archived view one using the approved live single-axis checks."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np


def read(path):
    return json.loads(path.read_text())


root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
anchor=Path(sys.argv[1]).resolve()
out=Path(sys.argv[2]).resolve()
assert anchor.parent==out.parent==root
assert subprocess.check_output(['findmnt','-n','-T',str(root),'-o','UUID']).decode().strip()=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
home=Path(__file__).resolve().parent
code=home/'fault_pose_rebound_step'
pinned=read(code/'sources.json')
assert pinned['wider_board_step.py']=='37265eb81397e2dd6bf6950f43e4c47fb35f9cd8998f228be0e8054f4be68279'
milestone=Path(sys.argv[3]).resolve() if len(sys.argv)>3 else None
milestone_record=read(milestone) if milestone else None
if milestone_record:
    capture=Path(milestone_record['board_station'])/'board_observations.json'
    route=Path(milestone_record['geometry_route'])
    for source, expected in ((capture,milestone_record['board_station_sha256']),
                             (route,milestone_record['geometry_route_sha256'])):
        assert hashlib.sha256(source.read_bytes()).hexdigest()==expected
    assert read(route)['steps'][milestone_record['route_row_zero_based']]['q_deg']==milestone_record['q_deg']
goal=np.array(milestone_record['q_deg'] if milestone
              else read(home/'new_board_view_options.json')['initial']['q_deg'])
out.mkdir()
if milestone:
    shutil.copyfile(milestone,out/'milestone.json')
timeline=[]
outcome='incomplete'


def read_station(station):
    result=read(station/'terminal.json')
    assert result['status']=='completed' and result['commands_published']==1
    assert result['archive_writer']['archive_complete']
    filename,=station.glob('*_post_hold_geometry.json')
    return np.degrees(read(filename)['accepted_positions_rad'][:6])


try:
    previous=anchor
    initial_q=read_station(anchor)
    if milestone:
        assert np.max(np.abs(initial_q-np.array(milestone_record['first_start_deg'])))<=.15
    for step in range(1,14):
        if (out/'STOP_AFTER_STEP').exists():
            raise RuntimeError('stop requested')
        q=read_station(previous)
        delta=goal-q
        if np.max(np.abs(delta))<=1.4:
            outcome='near_frozen_milestone' if milestone else 'near_archived_initial_pose'
            break
        assert np.max(np.abs(delta))<12.
        if shutil.disk_usage(root).free < 2 * 1024 ** 3:
            outcome='recording_space_insufficient_for_next_step'
            break
        ranking_command=['tools/with_local_realsense_sdk.sh',sys.executable,'-sB',
                         str(home/'rank_initial_axis.py'),str(previous)]
        if milestone:
            ranking_command.append(str(out/'milestone.json'))
        ranked=subprocess.run(ranking_command,check=True,text=True,capture_output=True)
        eligible=[row for row in json.loads(ranked.stdout) if row['accepted']]
        if not eligible:
            outcome='no_remaining_original_full_box_projection_pass'
            (out/'final_ranking.json').write_text(ranked.stdout)
            break
        if milestone:
            direction=goal-initial_q
            def route_error(row):
                q_next=q.copy()
                j=row['joint']-1
                q_next[j]=row['commanded_q_deg'][j]
                distance=q_next-initial_q
                progress=np.clip(distance@direction/(direction@direction),0.,1.)
                offset=distance-progress*direction
                return offset@offset-0.1*min(row['edge_px']-20.,50.)
            selected=min(eligible,key=route_error)
        else:
            selected=min(eligible,key=lambda row:((row['joint'] not in (2,3)), -row['edge_px']))
        joint=selected['joint']-1
        assert all(hashlib.sha256((code/name).read_bytes()).hexdigest()==h for name,h in pinned.items())
        station=root/(out.name+f'_s{step:02d}_j{joint+1}')
        command=['tools/with_local_realsense_sdk.sh',sys.executable,'-sB','-u',
                 str(code/'wider_board_step.py'),'--out',str(station),'--joint',str(joint+1),
                 '--words='+str(selected['words']),'--previous',str(previous),'--execute']
        print('STEP', step, 'joint', joint+1, 'remaining_deg', np.round(delta,2).tolist(),flush=True)
        with (out/f'{step:02d}.log').open('xb') as log:
            completed=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
        result=dict(step=step,command=command,runner_returncode=completed.returncode,output=str(station),
                    offline_ranking=json.loads(ranked.stdout))
        timeline.append(result)
        if (station/'terminal.json').exists():
            result['terminal']=read(station/'terminal.json')
        if completed.returncode:
            outcome='original_step_stopped'
            raise SystemExit(completed.returncode)
        new_q=read_station(station)
        result['q_rad']=np.radians(new_q).tolist()
        assert abs(goal[joint]-new_q[joint]) < abs(delta[joint])+1e-9
        previous=station
    else:
        if np.max(np.abs(goal-read_station(previous)))<=1.4:
            outcome='near_frozen_milestone' if milestone else 'near_archived_initial_pose'
        else:
            outcome='bounded_step_count_reached'
finally:
    with (out/'summary.json').open('x') as stream:
        json.dump(dict(goal_deg=goal.tolist(),status=outcome,final_closed_station=str(previous),
                       steps=timeline),stream,indent=2)
    print('DONE',outcome,'closed_station',previous,flush=True)
