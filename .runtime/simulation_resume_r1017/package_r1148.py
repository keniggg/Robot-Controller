import difflib,json,sys,zipfile
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.isolation import _storage
from simulation_validation.evidence import reference,write_new
from simulation_validation.render_kit_delivery import artifacts
from simulation_validation.gpu_wire import sha
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'windows_render_package_r1148'
checks=C/'render_functional_checks_r1147/results.json';assert json.loads(checks.read_bytes())['all_passed']
manifest=C/'source_manifest_r1147.json'
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
storage,binding=_storage(out,'ssd');out.mkdir();kit=out/'kit';kit.mkdir()
oldkit=C/'windows_render_package_r647/kit';previous=json.loads((oldkit/'render-kit.json').read_bytes())['files'];source=W/'simulation_validation'
mapping={n:source/('render_wire_v2.py' if n=='render_wire.py' else n) for n in previous};files={n:reference(p)['sha256'] for n,p in mapping.items()}
changed=sorted(n for n in files if files[n]!=previous[n]);assert changed==['render_wire.py','windows_render_worker.py']
archive=kit/'render-kit.zip'
with zipfile.ZipFile(oldkit/'render-kit.zip') as old,zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
 for n,p in mapping.items():z.writestr(n,p.read_bytes())
 z.writestr('reviewed_files.json',json.dumps(files,indent=2)+'\n')
 for n in changed:
  patch=''.join(difflib.unified_diff(old.read(n).decode().splitlines(True),mapping[n].read_text().splitlines(True),fromfile='r3-pixel-center/'+n,tofile='r4-functional/'+n));z.writestr(n+'.patch',patch)
 z.write(source/'WINDOWS_RENDER_FUNCTIONAL_R4.md','WINDOWS_RENDER_FUNCTIONAL_R4.md')
with zipfile.ZipFile(archive) as z:assert z.testzip() is None and all(sha(z.read(n))==h for n,h in files.items())
meta=dict(schema=1,kind='explicit_local_windows_rgbd_renderer_review',release='windows-rtx4070-rgbd-20261112-r4-functional',files=files,bundle_name=archive.name,bundle_sha256=reference(archive)['sha256'],bundle_bytes=archive.stat().st_size,auto_execute=False,local_windows_review_required=True,new_dependencies=[],mujoco_version='3.2.3',width=653,height=489,capture_hz=15,physics_owner='Ubuntu',physical_steps=0,complete_task_trials=0,windows_gpu_tested=False,windows_latency_accepted=False,changed_files=changed,previous_four_hashes=previous,ubuntu_source_mapping={n:reference(p) for n,p in mapping.items()},offline_checks=reference(checks),policy_plan=reference(C/'render_functional_policy_r1146/criteria.json'),default_capture_budgets_sec=[120,2],qualified_optin_capture_budgets_sec=[120,4],network_timeout_sec=5,session_limit_sec=1800,new_qualification_required=True,next_scope='fresh120historical states atdefault120/2 only after Windowslocalreview; no physics or lift')
write_new(kit/'render-kit.json',meta);artifacts(kit)
write_new(out/'receipt.json',dict(storage_binding=binding,source_manifest=reference(manifest),kit=reference(kit/'render-kit.json'),zip=reference(archive),checks=reference(checks),source_files=files,windows_installation_complete=False,new_worker_qualified=False,previous_R3_qualification_not_relabelled=True))
(out/'launcher.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print(json.dumps(dict(bundle_sha256=meta['bundle_sha256'],bytes=meta['bundle_bytes'],worker_files=files),ensure_ascii=False))
