"""Offline metrics from already canonical observations only; no image detection/fit."""
from pathlib import Path
import importlib.util,json,hashlib,csv
ROOT=Path('/home/zhuyupei/alicia_wa_full');P=Path(__file__).resolve().parent
A=ROOT/'.runtime/handeye_external_second_axis_20261124_a01';R=ROOT/'.runtime/handeye_external_wide_rotation_20261124_a01'
spec=importlib.util.spec_from_file_location('boundev',A/'evaluate.py');ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev)
b,metric,fk,refs,anchor,fingerprint=ev.setup();np=b.np
baselines={'second_axis_initial':ev.read(A/'batch_initial_baseline.json'),'roll_initial':ev.read(R/'batch_initial_baseline.json')}
new=[ev.read(P/('station_%02d.json'%i)) for i in range(1,6)];old=[ev.read(A/('station_%02d.json'%i)) for i in range(1,8)]
def evaluate(r,base):
 q=np.asarray(r['q_rad']);C=np.asarray(r['T_camera_board']);q0=np.asarray(base['q_rad']);C0=np.asarray(base['T_camera_board']);img_rel=C0[:3,:3]@C[:3,:3].T;img_vec=metric.from_matrix(img_rel).as_rotvec();img_angle=np.linalg.norm(img_vec);img_axis=img_vec/img_angle
 scores={}
 for name,v in refs.items():
  X=np.asarray(v['X_tool_camera_link']);Bc0=fk(q0)@X;Bci=fk(q)@X;T0=Bc0@C0;Ti=Bci@C;normal=((Ti@b.GRID.T-T0@b.GRID.T)[:3].T@T0[:3,2])*1000;fr=Bc0[:3,:3].T@Bci[:3,:3];fv=metric.from_matrix(fr).as_rotvec();fa=np.linalg.norm(fv)
  scores[name]=dict(origin_mm=float(np.linalg.norm(Ti[:3,3]-T0[:3,3])*1000),center_mm=float(np.linalg.norm((Ti@b.CENTER-T0@b.CENTER)[:3])*1000),nine_signed_normal_mm=normal.tolist(),nine_max_abs_normal_mm=float(np.max(abs(normal))),rotation_deg=float(np.linalg.norm(metric.from_matrix(T0[:3,:3].T@Ti[:3,:3]).as_rotvec())*180/np.pi),fk_camera_rotation_deg=float(np.degrees(fa)),fk_axis_initial_camera_link=(fv/fa).tolist(),rgb_vs_fk_axis_angle_deg=float(np.degrees(np.arccos(np.clip(img_axis@(fv/fa),-1,1)))))
 return dict(baseline_stamp_ns=base['stamp_ns'],joint_delta_deg=np.degrees(q-q0).tolist(),rgb_camera_rotation_deg=float(np.degrees(img_angle)),rgb_axis_initial_camera_link=img_axis.tolist(),scores=scores)
rows=[]
for r in old+new:
 rows.append(dict(station=r['station'],stamp_ns=r['stamp_ns'],role=r['role'],source_original_scores=r['scores'],relative={n:evaluate(r,v) for n,v in baselines.items()}))
def stats(v):return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)))
def summarize(rr):
 out={}
 for name in refs:
  out[name]={'training_reference':{k:stats([r['source_original_scores'][name][k] for r in rr]) for k in ['origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg']}}
  for baseline in baselines:
   out[name][baseline]={k:stats([r['relative'][baseline]['scores'][name][k] for r in rr]) for k in ['origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg']}
 return out
ends={}
for pre in ['handeye_wide_second_axis_20261124T034158984202Z','handeye_wide_second_axis_fast_20261124T035404646969Z','handeye_wide_second_axis_reorder_20261124T035841461154Z']:
 f=ev.M/pre/'END.json';ends[str(f)]={'sha256':ev.sha(f),'content':ev.read(f)}
result=dict(candidate_sha256=ev.EXPECTED,new_count=5,combined_second_direction_completed_count=12,all_external_to_candidate=True,fit_calls=0,pnp_recomputations_in_this_summary=0,source_ends=ends,baseline_sources={str(q):ev.sha(q) for q in [A/'batch_initial_baseline.json',R/'batch_initial_baseline.json']},rows=rows,new_five_summary=summarize(rows[7:]),combined_twelve_summary=summarize(rows),interpretation='Image PnP rotation is observed from the board; measured-joint FK is model-derived. Neither is independent angular ground truth. Prior cached station files and failures remain unchanged.',acceptance_eligible=False,script_sha256=ev.sha(__file__))
ev.save(P/'FINAL_EXTERNAL_INCREMENT.json',result)
print('LAST',json.dumps(rows[-1],ensure_ascii=False));print('SUMMARY',json.dumps(result['combined_twelve_summary'],ensure_ascii=False))
with (P/'per_station.csv').open('x',newline='') as f:
 w=csv.writer(f);w.writerow(['station','stamp_ns','baseline','calibration','center_mm','normal_max_mm','rotation_deg','rgb_angle_deg','fk_angle_deg'])
 for r in rows:
  for baseline,rr in r['relative'].items():
   for cal,ss in rr['scores'].items():w.writerow([r['station'],r['stamp_ns'],baseline,cal,ss['center_mm'],ss['nine_max_abs_normal_mm'],ss['rotation_deg'],rr['rgb_camera_rotation_deg'],ss['fk_camera_rotation_deg']])
