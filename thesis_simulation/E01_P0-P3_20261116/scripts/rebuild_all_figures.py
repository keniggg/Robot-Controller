"""Rebuild every delivered thesis figure from saved data, without acquisition."""
from pathlib import Path
import argparse,csv,json,os,subprocess,sys

def main():
 p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);p.add_argument('--output-dir',type=Path);a=p.parse_args();root=a.root.resolve();out=(a.output_dir or root/'figures').resolve()
 sys.path.insert(0,str(root/'project/visualization'))
 from figure_engine import generate,verify_storage
 verify_storage(root,out)
 env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',MPLCONFIGDIR=str(root/'logs/.mplcache'))
 entries=generate(root,out,list(range(1,11)))
 cam=subprocess.run([sys.executable,'-B',str(root/'project/analysis/analyze_camera_history.py'),'--root',str(root),'--output-dir',str(out)],env=env,capture_output=True,text=True)
 if cam.returncode:raise RuntimeError(cam.stdout+cam.stderr)
 c=json.loads((out/'manifests/camera_history_figure_manifest.json').read_text())
 entry={'figure_id':c['figure_id'],'thesis_figure_number':None,'title':c['title'],'scope':c['scope'],'script_path':c['script_path'],'source_script_sha256':{c['script_path']:c['script_sha256']},'input_data_paths':[x['path'] for x in c['data_inputs']],'input_data_sha256':{x['path']:x['sha256'] for x in c['data_inputs']},'processed_input_path':c['processed_csv'],'processed_input_sha256':c['processed_sha256'],'trial_ids':[],'real_session_ids':c['real_session_ids'],'metrics':['condition-local missing depth','short-burst temporal variation'],'processing_parameters':{'native_frames':30,'bursts':3,'absolute_error_calibrated':False},'model_versions':[],'git_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),'python_environment':{'python':c['python'],'numpy':c['numpy'],'matplotlib':c['matplotlib']},'generated_at':c['generated_at'],'png_path':c['png_path'],'pdf_path':c['pdf_path'],'sha256':{'png':c['png_sha256'],'pdf':c['pdf_sha256']}}
 fm_path=out/'manifests/figure_manifest.json';fm=json.loads(fm_path.read_text());fm['figures']=[x for x in fm['figures'] if x['figure_id']!=c['figure_id']]+[entry];fm['input_integrity_sha256'].update(entry['input_data_sha256']);fm['all_delivered_figure_count']=len(fm['figures'])
 data=json.dumps(fm,ensure_ascii=False,indent=2)+'\n';fm_path.write_text(data);(out/'figure_manifest.json').write_text(data)
 lineage=out/'manifests/data_lineage.csv'
 with lineage.open(newline='') as f:cols=next(csv.reader(f))
 with lineage.open('a',newline='') as f:
  w=csv.DictWriter(f,fieldnames=cols)
  for item in c['data_inputs']:
   w.writerow(dict(figure_id=c['figure_id'],figure_path=c['png_path'],script_path=c['script_path'],input_data_path=item['path'],trial_id='',object_id='',metric='historical D405 condition-local descriptive quality',config_path='camera_history/inventory/d405/camera_profiles.json',source_commit=entry['git_commit'],generated_at=c['generated_at'],sha256=c['png_sha256'],input_sha256=item['sha256'],input_role='real_history_evidence'))
 (out/'data_lineage.csv').write_bytes(lineage.read_bytes())
 if a.output_dir is None:
  (root/'figure_manifest.json').write_text(data);(root/'data_lineage.csv').write_bytes(lineage.read_bytes())
 (out/'manifests/rebuild_result.json').write_text(json.dumps({'status':'pass','figure_count':len(fm['figures']),'scope':'10 pilot figures including two unavailable panels, plus real-camera evidence figure','new_simulation_started':False},indent=2)+'\n')
 print(json.dumps({'status':'pass','figures':len(fm['figures']),'output_dir':str(out)}))
if __name__=='__main__':main()
