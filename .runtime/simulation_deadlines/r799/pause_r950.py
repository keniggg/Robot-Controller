"""One user-authorized deadline; exact campaign ownership, no automatic resume."""
import argparse,datetime,hashlib,io,json,os,subprocess,sys,tarfile,time,zipfile
from pathlib import Path
from html import escape
import xml.etree.ElementTree as ET
MODULES={'simulation_validation.a_physics_run','simulation_validation.prediction_run',
         'simulation_validation.gpu_broker','simulation_validation.gpu_registration_dispatch',
         'simulation_validation.render_broker'}
PATTERNS=['simulation-gpu-render-task-*.service','simulation-render-data-*.service',
          'simulation-campaign-r799-*.service','simulation-cuda-data-v1.service',
          'simulation-cuda-qualifier-v1.service']
def ref(p):
 p=Path(p);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,d):
 p=Path(p);t=p.with_name(p.name+'.tmp');raw=json.dumps(d,ensure_ascii=False,indent=2).encode();t.write_bytes(raw)
 assert t.read_bytes()==raw;os.replace(t,p)
def inside(p,root):
 p=Path(p);return p.is_absolute() and p.resolve()==p and root in p.parents
def match(argv,root,unit):
 try:
  if '-m' in argv:
   i=argv.index('-m')
   if argv[i+1] not in MODULES or argv[i+2]!='run':return False
   return inside(argv[argv.index('--output')+1],root)
  if unit.startswith('simulation-campaign-r799-'):
   return any(inside(x,root/'timed_pause_r799'/'helpers') for x in argv if x.endswith('.py'))
 except (ValueError,IndexError,OSError):pass
 return False
def info(unit):
 p=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','-p','MainPID','-p','ControlGroup'],capture_output=True,text=True,timeout=5)
 return dict(s.split('=',1) for s in p.stdout.splitlines() if '=' in s)
def owned(root):
 p=subprocess.run(['systemctl','--user','list-units','--all','--plain','--no-legend','--no-pager',*PATTERNS],capture_output=True,text=True,check=True,timeout=8)
 result=[]
 for line in p.stdout.splitlines():
  unit=line.split()[0];d=info(unit)
  if d.get('ActiveState') not in ('active','activating','deactivating'):continue
  pid=int(d.get('MainPID','0'))
  if pid<=0:continue
  try:
   proc=Path('/proc')/str(pid);raw=(proc/'cmdline').read_bytes();argv=raw.decode().rstrip('\0').split('\0')
   start=int((proc/'stat').read_text().rsplit(')',1)[1].split()[19])
   if match(argv,root,unit):result.append(dict(unit=unit,pid=pid,start_ticks=start,argv_sha256=hashlib.sha256(raw).hexdigest(),argv=argv,unit_info=d))
  except (OSError,ValueError):continue
 return result
def same(row,root):
 return any(d['unit']==row['unit'] and d['pid']==row['pid'] and d['start_ticks']==row['start_ticks'] and d['argv_sha256']==row['argv_sha256'] for d in owned(root))
def disk(c):
 m=Path(c['mount']);u=Path('/dev/disk/by-uuid')/c['uuid'];root=Path(c['root'])
 if not m.is_mount() or m.stat().st_dev!=c['device'] or u.stat().st_rdev!=c['device'] or root.stat().st_dev!=c['device']:
  raise RuntimeError('selected SSD unavailable or changed; no storage fallback')
 return root

def snapshot(c):
 root=disk(c);records=[]
 files=list((root/'checkpoint').glob('PROGRESS_R*.json'))
 for rel in ['link_r*/experiments/*/physics/worker_results.json','link_r*/experiments/*/physics/progress.json','link_r*/experiments/*/physics/production_graph/original_attempt/results.json']:
  files.extend(root.glob(rel))
 for f in files:
  if f.is_symlink() or f.stat().st_size>8*1024**2:continue
  raw=f.read_bytes();row=dict(path=str(f),sha256=hashlib.sha256(raw).hexdigest(),bytes=len(raw))
  try:
   d=json.loads(raw);row['summary']={k:d[k] for k in ['status','run_id','real_steps','simulation_time_sec','total_physical_steps','terminal_reason','full_task_passed','closure_completed','success'] if k in d}
  except ValueError:row['live_parse_incomplete']=True
  records.append(row)
 manifests=sorted(root.glob('source_manifest_r*.json'),key=lambda p:(int(p.stem[len('source_manifest_r'):].rstrip('abcdefghijklmnopqrstuvwxyz')),p.stem))
 return dict(at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),records=records,
             latest_source_manifest=ref(manifests[-1]) if manifests else None,owned=owned(root),acceptance_not_inferred=True)
def save_sources(c,out):
 workspace=Path(c['workspace']);files=[p for p in (workspace/'simulation_validation').rglob('*') if p.is_file() and p.suffix in ('.py','.cpp','.hpp')]
 expected={str(p.relative_to(workspace)):ref(p)['sha256'] for p in files};archive=out/'sources_at_pause.tar.gz'
 with tarfile.open(archive,'x:gz') as z:
  for p in files:z.add(p,arcname=str(p.relative_to(workspace)),recursive=False)
 with tarfile.open(archive) as z:
  assert {m.name:hashlib.sha256(z.extractfile(m).read()).hexdigest() for m in z.getmembers()}==expected
 save(out/'source_recovery.json',dict(archive=ref(archive),members=expected,readback_verified=True))
def document(c,out,receipt):
 root=Path(c['root']).parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md'
 text='R799 用户五小时期限已到；实际记录时间 '+receipt['at_utc']+'。已保存暂停前后进度索引和源码恢复包；所属实验服务暂停完成='+str(receipt['pause_complete'])+'。保留常驻查看器和Windows监听器，等待用户明确恢复。任务验收按各次原结果，不由本暂停回执推断。'
 wb=word.read_bytes();ib=index.read_bytes();(out/'before.docx').write_bytes(wb);(out/'before_index.md').write_bytes(ib)
 with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
 doc=dict((i.filename,b) for i,b in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0
 doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(text)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=out/'updated.docx'
 with zipfile.ZipFile(tmp,'x') as z:
  for i,b in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else b)
 with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
 assert word.read_bytes()==wb;os.replace(tmp,word)
 tmp=out/'updated_index.md';tmp.write_bytes(ib+('\n\n'+text+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
def main():
 p=argparse.ArgumentParser();p.add_argument('--request',type=Path,required=True);p.add_argument('--inspect-only',action='store_true');p.add_argument('--self-test',action='store_true');a=p.parse_args();c=json.loads(a.request.read_text());root=Path(c['root'])
 if a.self_test:
  for module in MODULES:
   args=['python3','-B','-m',module,'run','--output',str(root/'test')]
   assert match(args,root,'simulation-gpu-render-task-test.service')
   assert not match(args[:-1]+[str(root)+'-other/test'],root,'simulation-gpu-render-task-test.service')
   assert not match(args[:4]+['plan']+args[5:],root,'simulation-gpu-render-task-test.service')
  assert not match(['python3','-m','real_robot','run','--output',str(root/'test')],root,'simulation-gpu-render-task-test.service')
  assert not match(['python3','-m','simulation_validation.resident_display','run','--output',str(root/'test')],root,'simulation-resident-display-r721.service')
  print('17 exact ownership checks passed; no process changes');return
 if a.inspect_only:
  disk(c);print(json.dumps(dict(deadline_utc=c['deadline_utc'],owned=owned(root)),ensure_ascii=False));return
 if time.time()<c['deadline_epoch_sec']:raise RuntimeError('refusing to pause before user deadline')
 out=Path(c['output']);actions=[];storage_error=None
 try:
  disk(c);save(out/'before_pause.json',snapshot(c));save(root/'checkpoint/PAUSED.json',dict(user_paused=True,resume_requires_user=True,reason='user_requested_five_hour_deadline',deadline_utc=c['deadline_utc'],request=ref(a.request)))
 except Exception as exc:storage_error=repr(exc)
 # The pause still stops owned experiments if the selected disk disappeared.
 for _ in range(2):
  targets=owned(root)
  for row in targets:
   if same(row,root):
    r=subprocess.run(['systemctl','--user','stop',row['unit']],capture_output=True,text=True,timeout=35)
    actions.append(dict(owner=row,returncode=r.returncode,stderr=r.stderr))
  if not owned(root):break
 remaining=owned(root);receipt=dict(at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),deadline_utc=c['deadline_utc'],user_paused=True,resume_requires_user=True,pause_complete=not remaining,remaining=remaining,actions=actions,storage_error=storage_error,windows_watchers_and_resident_viewer_untouched=True)
 if storage_error is None:
  save(out/'after_pause.json',snapshot(c));save(out/'receipt.json',receipt);save_sources(c,out);document(c,out,receipt)
  with (root/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\nR799：五小时期限到达，已保存并暂停。等待明确恢复。回执：'+str(out/'receipt.json')+'\n')
 print(json.dumps(receipt,ensure_ascii=False));return 0 if receipt['pause_complete'] and storage_error is None else 1
if __name__=='__main__':raise SystemExit(main())
