"""Finite parallel integrity audit of source and selected historical evidence."""
from pathlib import Path
import argparse,json,hashlib,os,time,resource,subprocess,concurrent.futures

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for z in iter(lambda:f.read(1048576),b''):h.update(z)
 return h.hexdigest()
def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path,required=True);a.add_argument('--jobs',type=int,default=8);x=a.parse_args();b=x.root.resolve()
 import sys
 sys.path.insert(0,str(b/'project/scripts'));from storage_guard import verify
 verify(b)
 if not 1<=x.jobs<=8:raise ValueError('maximum 8 workers')
 t=time.monotonic();cpu=time.process_time();ru0=resource.getrusage(resource.RUSAGE_SELF);data=json.loads((b/'source_snapshot/original_repo_manifest.json').read_text());cases=[]
 for i,e in enumerate(data['copied_files']):cases.append({'case_id':'source_%05d'%i,'source':e['source'],'copy':str(b/e['copy']),'sha256':e['sha256'],'size':e['size_bytes']})
 raw=json.loads((b/'camera_history/inventory/selected_copy_manifest.json').read_text())
 for i,e in enumerate(raw['files']):cases.append({'case_id':'real_sample_%05d'%i,'source':e['source_path'],'copy':str(b/e['copy_path']),'sha256':e['sha256'],'size':e['bytes']})
 jobs=min(x.jobs,len(os.sched_getaffinity(0)),len(cases));shards=[[] for _ in range(jobs)];sizes=[0]*jobs
 for e in sorted(cases,key=lambda e:e['size'],reverse=True):
  k=min(range(jobs),key=lambda k:sizes[k]);shards[k].append(e);sizes[k]+=e['size']
 out=b/'logs/integrity';out.mkdir(parents=True,exist_ok=True)
 def worker(k):
  z=time.monotonic();failures=[]
  for e in shards[k]:
   try:
    for key in ['source','copy']:
     if sha(e[key])!=e['sha256']:failures.append({'case_id':e['case_id'],'path':e[key],'reason':'SHA256 mismatch'})
   except Exception as ex:failures.append({'case_id':e['case_id'],'error':repr(ex)})
  result={'worker':k,'cases':[e['case_id'] for e in shards[k]],'checked_bytes_one_side':sizes[k],'wall_sec':time.monotonic()-z,'failures':failures};(out/('shard_%02d.json'%k)).write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');return result
 with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:results=list(pool.map(worker,range(jobs)))
 ids=[i for r in results for i in r['cases']]
 assert len(ids)==len(cases)==len(set(ids))
 states=[]
 for i,r in enumerate(data['repositories']):
  result=subprocess.run(['git','-C',r['path'],'status','--porcelain=v1','--untracked-files=normal'],env=dict(os.environ,GIT_OPTIONAL_LOCKS='0'),capture_output=True,text=True,timeout=180)
  states.append({'path':r['path'],'returncode':result.returncode,'status_matches_baseline':result.stdout==r['status'],'final_status':result.stdout,'baseline_status_file':'source_snapshot/git_status_%d.txt'%i})
 ru=resource.getrusage(resource.RUSAGE_SELF)
 summary={'status':'PASS' if not any(r['failures'] for r in results) and all(s['status_matches_baseline'] for s in states) else 'REVIEW_REQUIRED','case_count':len(cases),'source_file_count':len(data['copied_files']),'selected_real_file_count':len(raw['files']),'workers_actual':jobs,'shard_cases_no_omission_no_duplicate':True,'wall_sec':time.monotonic()-t,'cpu_sec':time.process_time()-cpu,'peak_rss_kib':ru.ru_maxrss,'block_input_delta':ru.ru_inblock-ru0.ru_inblock,'block_output_delta':ru.ru_oublock-ru0.ru_oublock,'shards':[{'worker':r['worker'],'count':len(r['cases']),'wall_sec':r['wall_sec'],'failures':r['failures']} for r in results],'original_git_status':states,'note':'Immutable-source integrity verification, not a production algorithm regression or real grasp acceptance.'}
 (b/'reports/source_and_history_integrity.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k not in ['shards','original_git_status']},ensure_ascii=False))
 if summary['status']!='PASS':raise SystemExit(1)
if __name__=='__main__':main()
