"""Delete only byte-copied derived test images, then regenerate and compare."""
from pathlib import Path
import argparse,datetime,hashlib,json,os,resource,shutil,subprocess,sys,time,uuid

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();b=a.root.resolve();sys.path.insert(0,str(b/'project/scripts'));from storage_guard import verify
 verify(b);start=time.monotonic();ru0=resource.getrusage(resource.RUSAGE_CHILDREN)
 fm=json.loads((b/'figure_manifest.json').read_text());images=[]
 for f in fm['figures']:
  for kind in ['png','pdf']:
   source=Path(f[kind+'_path']);expected=f['sha256'][kind]
   if sha(source)!=expected:raise RuntimeError('canonical figure differs '+str(source))
   images.append({'figure_id':f['figure_id'],'kind':kind,'source':str(source),'relative':str(source.relative_to(b/'figures')),'sha256':expected})
 assert len(images)==22 and len({x['relative'] for x in images})==22
 work=b/'results'/('rebuild_validation_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6]);derived=work/'derived_test_copy';derived.mkdir(parents=True,exist_ok=False)
 for item in images:
  s=Path(item['source']);t=derived/item['relative'];t.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(s,t)
  if t.is_symlink() or sha(t)!=item['sha256'] or (s.stat().st_dev==t.stat().st_dev and s.stat().st_ino==t.stat().st_ino):raise RuntimeError('unsafe derived copy')
  item['derived_copy']=str(t)
 (work/'derived_copy_deletion_plan.json').write_text(json.dumps({'scope':'only copied derived PNG/PDF, never raw or canonical files','files':images},ensure_ascii=False,indent=2)+'\n')
 for item in images:
  t=Path(item['derived_copy']).resolve()
  if derived not in t.parents or t.suffix not in ['.png','.pdf']:raise RuntimeError('deletion outside finite derived copy')
  t.unlink()
 if any(Path(x['derived_copy']).exists() for x in images):raise RuntimeError('test deletion incomplete')
 cmd=[sys.executable,'-B',str(b/'scripts/rebuild_all_figures.py'),'--root',str(b),'--output-dir',str(derived)]
 r=subprocess.run(cmd,env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',MPLCONFIGDIR=str(b/'logs/.mplcache'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),capture_output=True,text=True);(work/'rebuild_command.log').write_text(r.stdout+r.stderr)
 if r.returncode:raise RuntimeError(r.stdout+r.stderr)
 comparisons=[]
 for item in images:
  target=derived/item['relative'];actual=sha(target);comparisons.append({'figure_id':item['figure_id'],'format':item['kind'],'canonical_path':item['source'],'regenerated_copy_path':str(target),'expected_sha256':item['sha256'],'actual_sha256':actual,'equal':actual==item['sha256']})
 # The regeneration must not change the canonical figures either.
 canonical_unchanged=all(sha(x['source'])==x['sha256'] for x in images)
 ru=resource.getrusage(resource.RUSAGE_CHILDREN);result={'status':'PASS' if all(x['equal'] for x in comparisons) and canonical_unchanged else 'FAIL','figure_count':11,'file_count':22,'deleted_only_derived_test_copies':True,'canonical_figures_unchanged':canonical_unchanged,'raw_data_deleted':False,'rebuild_command':cmd,'comparisons':comparisons,'wall_seconds':time.monotonic()-start,'child_cpu_seconds':ru.ru_utime+ru.ru_stime-ru0.ru_utime-ru0.ru_stime,'child_peak_rss_kib':ru.ru_maxrss,'scope':'same saved inputs and environment; no new simulation/robot trials'}
 (work/'rebuild_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');(b/'reports/figure_rebuild_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ['comparisons','rebuild_command']},ensure_ascii=False))
 if result['status']!='PASS':raise SystemExit(1)
if __name__=='__main__':main()
