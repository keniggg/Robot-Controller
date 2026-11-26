"""Freeze finite actuator inputs; source history read-only, no MuJoCo/ROS import."""
from pathlib import Path
import argparse,datetime,hashlib,json,os,sys,time
import numpy as np

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for c in iter(lambda:f.read(1048576),b''):h.update(c)
 return h.hexdigest()
def main():
 p=argparse.ArgumentParser();p.add_argument('--study-root',type=Path,required=True);p.add_argument('--start-source-time',type=float,default=230.);a=p.parse_args();r=a.study_root.resolve(strict=True);sys.path.insert(0,str(r/'project/scripts'));from storage_guard import verify
 verify(r);binding=json.loads((r/'parent_binding.json').read_text());parent=Path(binding['parent_root']);selection=json.loads((parent/'project/simulation/replay_states.json').read_text());source=Path(selection['source_path']);out=r/'inputs/dynamic_controls';out.mkdir(parents=True,exist_ok=False)
 initial=next(x for x in selection['states'] if abs(x['record']['state'][0]-a.start_source_time)<.001);line0=int(initial['source_line']);expected_model=selection['source_model_sha256'];digest=hashlib.sha256();controls=[];times=[];phases=[];line_ids=[];line_sha=[];begin=time.perf_counter();source_first=None;last=None
 with source.open('rb') as stream:
  for number,raw in enumerate(stream,1):
   digest.update(raw)
   if number<line0:continue
   row=json.loads(raw)
   if row['model_sha256']!=expected_model:raise RuntimeError('source model identity changed')
   if number==line0:
    if hashlib.sha256(raw).hexdigest()!=initial['source_line_sha256'] or row['state']!=initial['record']['state']:raise RuntimeError('source initialization differs from frozen selection')
    source_first=row;continue
   t=float(row['simulation_time_sec']);ctrl=row['measurement']['ctrl'];assert len(ctrl)==8
   controls.append(ctrl);times.append(t);phases.append(row.get('phase','unknown'));line_ids.append(number);line_sha.append(hashlib.sha256(raw).hexdigest());last=row
 if digest.hexdigest()!=selection['source_sha256']:raise RuntimeError('full source trajectory hash differs')
 assert source_first is not None and last is not None and len(times)>1
 dt=np.diff(np.r_[source_first['state'][0],times]);assert np.allclose(dt,.002,rtol=0,atol=1e-9)
 control=np.asarray(controls,np.float64);assert control.shape==(len(times),8) and np.isfinite(control).all()
 np.savez_compressed(out/'actuator_inputs.npz',initial_state=np.asarray(source_first['state'],np.float64),ctrl=control,source_times=np.asarray(times,np.float64),source_phases=np.asarray(phases),source_line_ids=np.asarray(line_ids,np.int64),source_line_sha256=np.asarray(line_sha),reference_final_state=np.asarray(last['state'],np.float64))
 manifest={'schema':1,'purpose':'bounded dynamic input replay: initialize once at source pregrasp, then ctrl only with real mj_step; no state prescription during stepping','source_path':str(source),'source_sha256':digest.hexdigest(),'source_model_sha256':expected_model,'source_line_count':number,'initial_source_line':line0,'initial_source_line_sha256':initial['source_line_sha256'],'initial_source_time':source_first['state'][0],'final_source_time':times[-1],'actuator_steps':len(times),'dt_s':.002,'state_spec':8191,'state_size':len(source_first['state']),'control_fields':['Joint1','Joint2','Joint3','Joint4','Joint5','Joint6','left_finger','right_finger'],'phase_names':sorted(set(phases)),'source_is_historical_control_not_new_prediction':True,'inputs_path':str((out/'actuator_inputs.npz').relative_to(r)),'inputs_sha256':sha(out/'actuator_inputs.npz'),'full_state_restores_allowed':1,'wall_seconds':time.perf_counter()-begin,'created_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'hardware_connected':False,'new_physics_steps_executed_by_extractor':0}
 (out/'input_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n');print(json.dumps(manifest,ensure_ascii=False))
if __name__=='__main__':main()
