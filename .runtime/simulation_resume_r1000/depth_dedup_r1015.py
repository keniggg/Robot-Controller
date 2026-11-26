import collections,json,os,shutil,subprocess,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'closed_depth_dedup_r1015'
roots=[C/('link_r'+l)/'experiments'/('gpu_render_task_r'+t)/'physics/rgbd' for l,t in [('887','889'),('895','897'),('903','905'),('915','917')]]
units=['simulation-gpu-render-task-r'+t+'.service' for t in ['889','897','905','917']]
def closed():
 assert all(unit_info(u).get('ActiveState') not in ('active','activating','deactivating') for u in units)
 for root in roots:
  p=subprocess.run(['lsof','-n','-Fn','+D',str(root)],capture_output=True,text=True,timeout=30)
  assert p.returncode in (0,1) and not [l for l in p.stdout.splitlines() if l.startswith('n') and l.endswith('.depth.npy')]
if sys.argv[1]=='plan':
 storage,binding=_storage(out,'ssd');out.mkdir();closed();rows=[];cache={};groups=collections.defaultdict(list);inode_paths=collections.Counter()
 for root in roots:
  for p in sorted(root.glob('*.depth.npy')):
   assert not p.is_symlink() and p.resolve()==p;s=p.stat();key=(s.st_dev,s.st_ino,s.st_mtime_ns,s.st_size)
   if key not in cache:cache[key]=reference(p)['sha256']
   r=dict(path=str(p),sha256=cache[key],device=s.st_dev,inode=s.st_ino,mtime_ns=s.st_mtime_ns,bytes=s.st_size,links=s.st_nlink,blocks=s.st_blocks*512);rows.append(r);groups[r['sha256']].append(r);inode_paths[(s.st_dev,s.st_ino)]+=1
 pairs=[];reclaim={}
 for h,items in groups.items():
  keeper=items[0];base=Path(keeper['path']).read_bytes()
  for r in items[1:]:
   if r['inode']==keeper['inode']:continue
   if inode_paths[(r['device'],r['inode'])]!=r['links']:continue
   assert Path(r['path']).read_bytes()==base
   pairs.append(dict(keeper=keeper,duplicate=r));reclaim[(r['device'],r['inode'])]=r['blocks']
 for n in ['891','899','907','919']:assert json.loads((C/('runtime_review_r'+n)/'results.json').read_bytes())['full_task_passed'] is False
 write_new(out/'plan.json',dict(roots=list(map(str,roots)),units=units,rows=rows,pairs=pairs,estimated_reclaimed_bytes=sum(reclaim.values()),files=len(rows),unique_inodes=len(cache),logical_content_removed=0,paths_removed=0,operation='atomic same-SSD hardlinks for identical closed-file bytes; all content and paths retained',free_before=shutil.disk_usage(C).free,storage_binding=binding));(out/'planner.py').write_bytes(Path(__file__).read_bytes());print(json.dumps(dict(files=len(rows),pairs=len(pairs),reclaim_gib=sum(reclaim.values())/1024**3)))
elif sys.argv[1]=='apply':
 plan=json.loads((out/'plan.json').read_bytes());dest=out/'application';storage,binding=_storage(dest,'ssd');dest.mkdir();closed();before=shutil.disk_usage(C).free;done=0;err=None
 def identity(r):
  p=Path(r['path']);assert p.parent in roots and not p.is_symlink();s=p.stat();assert (s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns)==(r['device'],r['inode'],r['bytes'],r['mtime_ns']);assert reference(p)['sha256']==r['sha256'];return p
 try:
  with (dest/'replacements.jsonl').open('x',buffering=1) as log:
   for pair in plan['pairs']:
    keeper=identity(pair['keeper']);duplicate=identity(pair['duplicate']);assert keeper.read_bytes()==duplicate.read_bytes();tmp=duplicate.with_name('.'+duplicate.name+'.r1015');assert not tmp.exists();os.link(keeper,tmp);os.replace(tmp,duplicate);assert reference(duplicate)['sha256']==pair['duplicate']['sha256'];done+=1;log.write(json.dumps(pair)+'\n')
  for r in plan['rows']:assert reference(r['path'])['sha256']==r['sha256']
 except BaseException as exc:err=repr(exc);raise
 finally:
  write_new(dest/'receipt.json',dict(state='complete' if err is None and done==len(plan['pairs']) else 'partial',plan=reference(out/'plan.json'),replacements=done,error=err,paths_removed=0,logical_bytes_removed=0,free_before=before,free_after=shutil.disk_usage(C).free,full_readback_verified=err is None,storage_binding=binding))
  (dest/'applier.py').write_bytes(Path(__file__).read_bytes())
 storage.validate(dest,expected=binding);print(json.dumps(dict(reclaimed_gib=(shutil.disk_usage(C).free-before)/1024**3,free_gib=shutil.disk_usage(C).free/1024**3)))
else:raise ValueError('explicit plan/apply required')
