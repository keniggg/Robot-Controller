"""Cached station metrics vs original translation baseline; no raw/image/fit."""
import argparse,hashlib,importlib.util,json,os
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
P=Path(__file__).resolve().parent
read=lambda p:json.loads(Path(p).read_text())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
a=argparse.ArgumentParser();a.add_argument('--snapshot',required=True);a=a.parse_args();plan=read(P/'FROZEN_PLAN.json');meta=read(P/(a.snapshot+'.json'))
spec=importlib.util.spec_from_file_location('boundev',plan['evaluator']);ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev);b,metric,fk,_,anchor,fingerprint=ev.setup();np=b.np;refs=plan['references'];baseline=read(P/'batch_initial_baseline.json');q0=np.asarray(baseline['q_rad']);C0=np.asarray(baseline['T_camera_board']);rows=[]
for f in meta['station_files']:
 r=read(f);q=np.asarray(r['q_rad']);C=np.asarray(r['T_camera_board']);image_rel=C0@np.linalg.inv(C);iv=metric.from_matrix(image_rel[:3,:3]).as_rotvec();ia=np.linalg.norm(iv);scores={}
 for name,v in refs.items():
  X=np.asarray(v['X_tool_camera_link']);BC0=fk(q0)@X;BCi=fk(q)@X;T0=BC0@C0;T=BCi@C;normal=((T@b.GRID.T-T0@b.GRID.T)[:3].T@T0[:3,2])*1000;frel=np.linalg.inv(BC0)@BCi
  scores[name]=dict(origin_mm=float(np.linalg.norm(T[:3,3]-T0[:3,3])*1000),center_mm=float(np.linalg.norm((T@b.CENTER-T0@b.CENTER)[:3])*1000),nine_signed_normal_mm=normal.tolist(),nine_max_abs_normal_mm=float(np.max(abs(normal))),rotation_deg=float(np.degrees(np.linalg.norm(metric.from_matrix(T0[:3,:3].T@T[:3,:3]).as_rotvec()))),fk_camera_translation_mm=float(np.linalg.norm(frel[:3,3])*1000),fk_camera_rotation_deg=float(np.degrees(np.linalg.norm(metric.from_matrix(frel[:3,:3]).as_rotvec()))))
 rows.append(dict(station=r['station'],stamp_ns=r['stamp_ns'],q_deg=r['q_deg'],joint_delta_deg=np.degrees(q-q0).tolist(),rgb_camera_translation_mm=float(np.linalg.norm(image_rel[:3,3])*1000),rgb_camera_rotation_deg=float(np.degrees(ia)),rgb_rotation_axis_initial_camera_link=(iv/ia).tolist(),scores_vs_initial=scores,scores_vs_PARK30_reference=r['scores'],canonical_source=str(f),canonical_sha256=sha(f)))
def stats(v):return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)))
summary={name:{key:stats([r['scores_vs_initial'][name][key] for r in rows]) for key in ['origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg']} for name in refs}
out={'fit_calls':0,'pnp_calls':0,'rows':rows,'summary_vs_initial':summary,'summary_vs_PARK30_reference':meta['summary_vs_PARK30_reference'],'baseline_source':str(P/'batch_initial_baseline.json'),'baseline_sha256':sha(P/'batch_initial_baseline.json'),'frame_interpretation':'C0 @ inverse(Ci) is camera motion inferred from fixed-board canonical PnP; inverse(FK(q0)X) @ FK(qi)X is measured-joint model prediction. No angular/translation independent ground truth.','completed_count':len(rows),'batch_final':False,'script_sha256':sha(__file__)}
with (P/(a.snapshot+'_baseline.json')).open('x') as f:json.dump(out,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
print('LAST',json.dumps(rows[-1]));print('SUMMARY',json.dumps(summary))
