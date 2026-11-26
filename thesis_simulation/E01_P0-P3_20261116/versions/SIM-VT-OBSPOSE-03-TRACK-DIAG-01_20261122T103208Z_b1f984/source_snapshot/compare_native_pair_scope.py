"""Counterfactual isolate scene state and finger-state components at the common stop-step reference."""
from convex_pair import *
import csv
g=PairGeometry()
p=P/'audit/init/independent_camera_settled/observed_start.json';readonly(p,P);initial=np.array(json.loads(p.read_bytes())['qpos'])
p=P/'results/final_two_feedback_rows.jsonl';readonly(p,P);r=json.loads(p.read_bytes().splitlines()[-1]);q=np.array(r['qpos']);ctrl=np.array(r['ctrl'])
lookup=D/'collision_analysis/reference_native_minima.csv'
with lookup.open(encoding='utf-8-sig') as f:
    row=next(v for v in csv.DictReader(f) if int(v['index'])==22835)
assert {row['world_a'],row['world_b']}=={'Link8','diagnostic_target'}
native_reference=float(row['min_world_m'])
cases=[]
for n,obj in [('current_observed_carton',q[8:]),('planning_carton',initial[8:])]:
    for s,fingers in [('command',ctrl[6:]),('planning_source_fingers',initial[6:8]),('stop_observed_fingers',q[6:8])]:
        z=g.query(np.r_[ctrl[:6],fingers,obj])
        cases.append(dict(object_pose=n,finger_state=s,arm_reference_step=22835,carton_z_m=obj[2],left_finger_m=fingers[0],
            right_finger_m=fingers[1],convex_distance_m=z['distance'],native_distance_at_own_planning_inputs_m=native_reference,
            difference_from_native_m=z['distance']-native_reference,upper_lower_interval_m=z['certificate_gap']))
with (D/'collision_analysis/stop_native_scene_crosscheck.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,cases[0].keys());w.writeheader();w.writerows(cases)

