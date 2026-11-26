from pathlib import Path
import hashlib,json,sys
root=Path(sys.argv[1]); dirs=root.parent
spec={
'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9':('experiment_manifest.json','results/acceptance.json','reports/SIM-VT-M3-ONLINE-01_总报告.md','configs/m3_online_dependencies.json','configs/observation_vision.json','configs/contact_limits.json','configs/contact_regions.json','configs/appearances/D.json','configs/tactile_contact_protocol.json','evidence/observed_start.json','audit/m3_same_worker_preflight_readback.json','audit/native_admission_readback.json','raw/contact_attempt_001/isolation_result.json','raw/contact_attempt_001/formal_first_anchor_gate.json','raw/contact_attempt_001/observation_result.json','results/coobs/coobservation_summary.json','results/coobs/online_latency_summary.json','results/physical_tactile_readback.json','handoff/交接汇总.json'),
'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561':('experiment_manifest.json','results/acceptance.json','reports/SIM-VT-REGION-RECOVERY-01_总报告.md','source/region_recovery.py','source/region_support_q2.py','source/replay_region_recovery.py','configs/region_recovery_protocol.json','configs/q2_region_support.json'),
'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508':('experiment_manifest.json','results/acceptance.json','reports/SIM-VT-CONTACT-COOBS-01_验收报告.md','audit/contact_runtime_reference_readback.json','audit/contact_native_readback.json','raw/contact_attempt_001/isolation_result.json','raw/contact_attempt_001/observation_result.json','evidence/observed_start.json'),
'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf':('manifest.json','results/acceptance.json','reports/SIM-VT-CONTROL-HANDOFF-01_总报告.md','audit/hold_source_manifest.json'),
'SIM-VT-COLLISION-ALIGN-01_20261120T033747Z_3443d1':('manifest.json','results/acceptance.json','reports/SIM-VT-COLLISION-ALIGN-01_同状态原生FCL结果.md','audit/native_fcl_source_manifest.json'),
'SIM-E04-B-GRIP-01_20261119T015908Z_784150':('sim_e04b_grip01_manifest.json','evaluation/acceptance.json','reports/SIM-E04-B-GRIP-01_夹指停止与保持结果.md','source/execution_manifest.json'),
}
def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''): h.update(b)
 return h.hexdigest()
versions={}
for key,files in spec.items():
 path=dirs/key; idx=path/'SHA256SUMS'; roster={(line[68:] if line[66:68]=='./' else line[66:]):line[:64] for line in idx.read_text().splitlines() if len(line)>66}; checked=[]; missing=[]
 for f in files:
  p=path/f
  if not p.is_file(): missing.append(f); continue
  actual=sha(p)
  if actual!=roster.get(f): raise ValueError((key,f,actual,roster.get(f)))
  rec={'path':f,'sha256':actual,'bytes':p.stat().st_size}
  if f.endswith('.json'):
   data=json.loads(p.read_text()); rec['top_level_keys']=list(data)[:30] if isinstance(data,dict) else sorted({k for row in data if isinstance(row,dict) for k in row})[:20]
   if isinstance(data,dict): rec['recorded_status']=data.get('status'); rec['identity']={k:data[k] for k in ('run_id','parent_snapshot_id','physical_source_group_id','source_step') if k in data}
  else:
   rec['document_heading']=p.read_text().splitlines()[0]
  checked.append(rec)
 if missing: raise FileNotFoundError((key,missing))
 versions[key]={'sealed_index_sha256':sha(idx),'files':checked}
cfg=json.loads((root/'configs/m3_online_dependencies.json').read_text()); retained=[]
for key,row in cfg['dependencies'].items():
 local=root/row.get('path','source_snapshot/external_readonly/render_scene_b.py'); d=sha(local); assert d==row['sha256']; retained.append(dict(name=key,path=local.relative_to(root).as_posix(),sha256=d))
w=root/'source_snapshot/external_readonly/carton_yolo_best.pt'; assert sha(w)==cfg['weights']['sha256']==sha(Path(cfg['weights']['path'])); retained.append(dict(name='weights',path=w.relative_to(root).as_posix(),sha256=sha(w)))
for name in ('observation_vision.json','contact_limits.json','contact_regions.json','appearances/D.json','tactile_contact_protocol.json'):
 p=root/'configs'/name; d=sha(p); assert sha(dirs/next(iter(spec))/'configs'/name)==d; retained.append(dict(name=name,path=p.relative_to(root).as_posix(),sha256=d))
result=dict(status='FROZEN_SOURCES_VERIFIED',parent_versions=versions,retained_frozen_inputs=retained,
            old_consumed_authority_excluded=True,scope='Independent research copy; hardware and production excluded')
with (root/'audit/frozen_parent_ledger.json').open('x',encoding='utf-8') as f: json.dump(result,f,ensure_ascii=False,indent=2); f.write('\n')
print(len(versions),sum(len(v['files']) for v in versions.values()),len(retained))
