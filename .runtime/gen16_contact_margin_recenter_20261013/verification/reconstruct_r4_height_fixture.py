"""Derive contact bands from saved analytic boundaries; no missing cloud invented."""
import json, hashlib, itertools
from pathlib import Path
import numpy as np
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.grasp.contact_height_margin import _line_intervals, evaluate_contact_height_margin
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M as PAIR
W=Path(__file__).resolve().parents[1]
p=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261013T094326.672604Z_0b39e4a7c8514b43b66ae320b8aaeea8/keyframes_audits/9e12828cc1e87b1d0ab9cdc2ff824ec9b1863d544266c9857599a9c5b7b48105.json')
a=json.loads(p.read_text());reg=np.array(a['multiview_surface']['latest_registration']['snapshot_to_reference_transform']);g=a['replay_geometry'];normal=np.array(g['support_normal_base']);center=reg[:3,:3]@np.array(a['multiview_surface']['fused_scene_geometry']['center_base_m'])+reg[:3,3]
gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
rows=[]
for r in a['stable_evaluations']:
 if (r.get('final_contact_rejection') or {}).get('code')!='CONTACT_HEIGHT_REGISTRATION_MARGIN':continue
 transforms=[]
 for s in r['execution_sequence']['stages']:
  t=quaternion_matrix(s['quaternion_xyzw']);t[:3,3]=s['position_m'];transforms.append(reg@t)
 t=transforms[2];rot=t[:3,:3];point=(rot.T@(center-t[:3,3])-PAIR)[[0,2]];h=np.array([0.,1.]);b=(rot.T@normal)[[0,2]]
 report=r['final_contact_height_margin']; low,high=report['contact_normal_translation_intervals_m'][0];minimum=report['minimum_contact_overlap_m']
 # At each exact analytic boundary, the finite pad/band intersection equals minimum.
 alternatives=[]
 for delta in (low,high):
  intervals=_line_intervals(point-b*delta,h)
  alternatives.append([('lower',hi-minimum) for lo,hi in intervals]+[('upper',lo+minimum) for lo,hi in intervals])
 matches=[]
 for ends in itertools.product(*alternatives):
  d=dict(ends)
  if set(d)!= {'lower','upper'} or d['lower']>=d['upper']:continue
  geom=dict(actual_T_base_tool0=t,planned_T_base_tool0=t,contact_center_base=center,contact_height_axis_base=rot[:,2],contact_height_bounds_m=[d['lower'],d['upper']],minimum_contact_overlap_m=minimum,support_normal_base=normal,support_offset_m=g['support_offset_m'],opening_width_m=.05)
  actual=evaluate_contact_height_margin(translation_evidence_limit_m=report['translation_evidence_limit_m'],gripper=gripper,**geom)
  def numbers(x):
   out=[]
   if isinstance(x,dict):
    for k in sorted(x):out.extend(numbers(x[k]))
   elif isinstance(x,list):
    for v in x:out.extend(numbers(v))
   elif type(x) in (float,int):out.append(x)
   return out
  expected_n=numbers(report);actual_n=numbers(actual)
  if len(expected_n)==len(actual_n) and np.allclose(actual_n,expected_n,rtol=0,atol=2e-12):matches.append((geom,actual))
 assert len(matches)==1,(r['tracking']['track_id'],matches,alternatives)
 geom,actual=matches[0]
 rows.append(dict(track_id=r['tracking']['track_id'],variant_index=r['variant_index'],geometry={k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in geom.items()},registered_sequence=[x.tolist() for x in transforms],original_report=report,maximum_numeric_reconstruction_error=float(np.max(np.abs(np.array(numbers(report))-np.array(numbers(actual)))))))
 print('reconstructed',rows[-1]['track_id'],geom['contact_height_bounds_m'],rows[-1]['maximum_numeric_reconstruction_error'])
out=dict(schema=1,source_path=str(p),source_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),scope='R4 original analytic boundary reconstruction, not raw fused-cloud replay',limitation='The rejected final plans and fused 1694-point cloud were not saved; contact bands are algebraically reconstructed from both saved exact contact-interval endpoints and independently cross-checked against every saved numeric margin field. No full measured-surface or executable-path success is claimed.',rows=rows)
assert len(rows)==2
path=W/'src/alicia_flexible_grasp_supervisor/tests/fixtures/gen16_r4_final_height_boundaries.json';path.write_text(json.dumps(out,indent=2,sort_keys=True)+'\n')
print(path)
