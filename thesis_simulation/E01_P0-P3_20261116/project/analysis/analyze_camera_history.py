"""Descriptive real-D405 audit figure; never a calibrated noise fit."""
import os
os.environ.setdefault('MPLCONFIGDIR',str(__import__('pathlib').Path(__file__).resolve().parents[2]/'logs/.mplcache'))
from pathlib import Path
import argparse,json,csv,hashlib,sys,datetime,platform
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,required=True);parser.add_argument('--output-dir',type=Path);a=parser.parse_args();b=a.root.resolve();output=(a.output_dir or b/'figures').resolve()
 sys.path.insert(0,str(b/'project/scripts'));from storage_guard import verify
 verify(b)
 if b not in output.parents:raise RuntimeError('figure output must remain within bound root')
 (output/'thesis_png').mkdir(parents=True,exist_ok=True);(output/'thesis_pdf').mkdir(parents=True,exist_ok=True);(output/'manifests').mkdir(parents=True,exist_ok=True)
 sessions_path=b/'camera_history/inventory/d405/sessions.json';sessions=json.loads(sessions_path.read_text())
 native=[s for s in sessions if s['native_frame_count']>0]
 rows=[]
 for s in native:
  planes=s['depth_planes'];npk=next(k for k in planes if 'native' in k);ak=next(k for k in planes if 'aligned' in k);rk=next(k for k in planes if 'rectified' in k)
  z=planes[npk];r={'session':s['session'],'position':Path(s['session']).name.split('_')[0],'frames':s['frame_count'],'duration_s':s['duration_ros_s'],'native_zero_ratio':z['zero_ratio_full_image_mean'],'aligned_zero_ratio':planes[ak]['zero_ratio_full_image_mean'],'rectified_canvas_zero_ratio':planes[rk]['zero_ratio_full_image_mean'],'apparent_temporal_std_median_mm':z['apparent_temporal_std_mm_on_all_frames_positive_pixels']['median'],'apparent_temporal_std_p90_mm':z['apparent_temporal_std_mm_on_all_frames_positive_pixels']['p90'],'source':'measured condition-local description, not absolute error / fitted noise sigma'}
  rows.append(r)
 out=output/'source';out.mkdir(parents=True,exist_ok=True)
 with (out/'native_burst_statistics.csv').open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 fig,axes=plt.subplots(1,3,figsize=(16,5));x=np.arange(len(rows));width=.24
 for i,(k,label) in enumerate([('native_zero_ratio','SDK native 640x480'),('aligned_zero_ratio','Aligned 640x480'),('rectified_canvas_zero_ratio','Rectified full canvas 653x489')]):
  axes[0].bar(x+(i-1)*width,[r[k]*100 for r in rows],width,label=label)
 axes[0].set_xticks(x);axes[0].set_xticklabels([r['position'] for r in rows]);axes[0].set_ylabel('Whole-image invalid depth (%)');axes[0].legend(fontsize=8);axes[0].set_title('Separate image domains / denominators')
 med=np.array([r['apparent_temporal_std_median_mm'] for r in rows]);p90=np.array([r['apparent_temporal_std_p90_mm'] for r in rows])
 axes[1].bar(x,med,color='#4488aa');axes[1].scatter(x,p90,marker='_',s=100,color='#cc7733',label='90th percentile across pixels');axes[1].legend(fontsize=8);axes[1].set_xticks(x);axes[1].set_xticklabels([r['position'] for r in rows]);axes[1].set_ylabel('Short-burst pixel temporal std (mm)');axes[1].set_title('10 frames / burst; positive in all frames')
 axes[2].axis('off');axes[2].text(.02,.97,'What the records support\n\n30 native frames = 3 short bursts in one scene\nEach burst spans about 0.6 s\n0.1 mm/count depth scale (not 1 mm/count)\n12,117 unmapped depth cells from rectification\n\nCondition-local missing patterns and variations:\nusable as descriptive constraints.\n\nNo external depth truth, controlled materials /\nangles / distances, or long-duration delivery data:\nno general D405 noise or latency model.\n\nSpatially and temporally correlated pixels are\nnot independent experimental replicates.',va='top',fontsize=11)
 fig.suptitle('Historical real D405 evidence: partially sufficient for local constraints',fontsize=16);fig.text(.5,.01,'Recorded-data audit only. Temporal variation is not absolute accuracy or a calibrated sensor-noise parameter.',ha='center',fontsize=10);fig.tight_layout(rect=(0,.04,1,.92))
 png=output/'thesis_png/figure_D405_history_evidence.png';pdf=output/'thesis_pdf/figure_D405_history_evidence.pdf'
 fig.savefig(png,dpi=180,metadata={'Software':'E01 isolated camera evidence audit'});fig.savefig(pdf,metadata={'Creator':'E01 isolated camera evidence audit','CreationDate':None,'ModDate':None});plt.close(fig)
 select=b/'camera_history/inventory/selected_copy_manifest.json';raw=json.loads(select.read_text())['files']
 inputs=[sessions_path,select,b/'camera_history/inventory/d405/audit.py',b/'camera_history/inventory/d405/integrity.json']+[b/r['copy_path'] for r in raw]
 manifest={'figure_id':'D405_history_evidence','paper_figure_number':None,'title':'Historical real D405 data sufficiency','script_path':str(Path(__file__).resolve()),'script_sha256':sha(__file__),'data_inputs':[{'path':str(p),'sha256':sha(p)} for p in inputs],'processed_csv':str(out/'native_burst_statistics.csv'),'processed_sha256':sha(out/'native_burst_statistics.csv'),'trial_ids':[],'real_session_ids':[r['session'] for r in rows],'scope':'condition-local descriptive audit; not formal E01 statistics or general calibrated D405 model','python':platform.python_version(),'numpy':np.__version__,'matplotlib':matplotlib.__version__,'png_path':str(png),'pdf_path':str(pdf),'png_sha256':sha(png),'pdf_sha256':sha(pdf),'generated_at':datetime.datetime.now(datetime.timezone.utc).isoformat()}
 (output/'manifests/camera_history_figure_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
 print(json.dumps({'rows':rows,'png':str(png),'pdf':str(pdf)},ensure_ascii=False))
if __name__=='__main__':main()
