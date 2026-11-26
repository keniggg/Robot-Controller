"""Read-only finite state selection from the accepted historical R1583 trajectory."""
from pathlib import Path
import json,hashlib
p=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1581/experiments/clock_full_r1583/physics')
f=p/'round_00/trajectory.jsonl'
thresholds=[0.,20.,40.,60.,80.,100.,120.,140.,160.,180.,200.,220.,230.,240.,244.,246.,247.,248.,248.6]
selected=[];digest=hashlib.sha256();i=0;first_contact=False;last=None
with f.open('rb') as stream:
 for line_number,raw in enumerate(stream,1):
  digest.update(raw);row=json.loads(raw);t=float(row['state'][0]);why=[]
  while i<len(thresholds) and t>=thresholds[i]:why.append('time_grid_'+str(thresholds[i]));i+=1
  contact=any(c.get('target_finger') for c in row.get('measurement',{}).get('contact_pairs',[]))
  if contact and not first_contact:why.append('first_recorded_target_finger_contact');first_contact=True
  if why:selected.append(dict(source_line=line_number,source_line_sha256=hashlib.sha256(raw).hexdigest(),selection_reason=why,record=row))
  last=dict(source_line=line_number,source_line_sha256=hashlib.sha256(raw).hexdigest(),selection_reason=['final_recorded_state'],record=row)
if not selected or selected[-1]['source_line']!=last['source_line']:selected.append(last)
result=dict(schema=1,kind='frozen_recorded_mujoco_state_selection_no_new_physics',source_path=str(f),source_sha256=digest.hexdigest(),source_line_count=line_number,source_model_sha256='2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea',first_target_finger_contact_selected=first_contact,states=selected)
Path('/tmp/e01_sim_adapter/replay_states.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps(dict(frames=len(selected),source_sha256=result['source_sha256'],first_contact=first_contact,times=[x['record']['state'][0] for x in selected])))
