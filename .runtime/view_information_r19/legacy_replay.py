import json,socket,sys
from pathlib import Path
class NoSocket(socket.socket):
    def __new__(cls,*a,**k):raise RuntimeError('offline sockets prohibited')
socket.socket=NoSocket
from test_reachable_observation_seed_replay import load_recorded_scene
from alicia_grasp_modes import reachable_observation_views as m
from alicia_flexible_grasp.robot.observation_arrival_reserve import observation_goal_error_bounds
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/planning_view_repair_20261027T071214Z/view_geometry')
rows=[]
for stem in ['supplement_view_joint_reserve_20261023','supplement_view_feasible_gain_20261023','supplement_view_seed_20261023']:
    args=load_recorded_scene(stem);args['max_seconds']=3.
    args['endpoint_error_bounds_rad']=observation_goal_error_bounds({n:dict(goal=.035) for n in args['fk'].names},args['fk'].names)
    candidates,audit=m.generate_reachable_observation_views(**args)
    rows.append(dict(stem=stem,candidates=candidates,audit=audit))
(out/'legacy_replay_r1.json').write_text(json.dumps(rows,indent=2)+'\n')
for row in rows:
    print(row['stem'],row['audit']['status'],len(row['candidates']))
    for d in row['audit']['directions']:
        print(d['gap_index'],d['accepted'],d.get('reason'),d.get('solver_message'),
            {k:v for k,v in d.get('endpoint_checks',{}).items() if isinstance(v,dict) and not v.get('ok',True)})
