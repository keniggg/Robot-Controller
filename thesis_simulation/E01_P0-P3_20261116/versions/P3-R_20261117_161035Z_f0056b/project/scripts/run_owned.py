"""Run one explicitly bounded owned task with resource and deadline records."""
from pathlib import Path
import argparse,datetime,json,os,signal,subprocess,sys,time

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--label',required=True);ap.add_argument('command',nargs=argparse.REMAINDER);a=ap.parse_args();r=a.root.resolve();sys.path.insert(0,str(r/'project/scripts'));from storage_guard import verify;from deadline_guard import check,PauseRequested
 verify(r);check(r)
 cmd=a.command[1:] if a.command and a.command[0]=='--' else a.command
 if not cmd or '/' in a.label:raise ValueError('explicit command and simple unique label required')
 import psutil
 log=r/'logs'/(a.label+'.log');registry=r/'logs/process_registry'/(a.label+'.json');result=r/'logs'/(a.label+'_result.json')
 if log.exists() or registry.exists() or result.exists():raise RuntimeError('owned label already used; refuse overwrite')
 env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='2',OMP_NUM_THREADS='2',LP_NUM_THREADS='2')
 begin=time.monotonic();samples=[];paused=False
 with log.open('x') as stream:
  stream.write('COMMAND '+repr(cmd)+'\n');stream.flush();p=subprocess.Popen(cmd,cwd=r,env=env,stdout=stream,stderr=subprocess.STDOUT)
  process=psutil.Process(p.pid);state={'label':a.label,'pid':p.pid,'create_time':process.create_time(),'command':cmd,'finished':False,'started_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat()};registry.write_text(json.dumps(state,indent=2)+'\n')
  while p.poll() is None:
   try:check(r)
   except PauseRequested:
    if not paused:paused=True;p.send_signal(signal.SIGINT)
   try:
    c=process.cpu_times();m=process.memory_info();io=process.io_counters();samples.append({'wall_s':time.monotonic()-begin,'cpu_user_s':c.user,'cpu_system_s':c.system,'rss_bytes':m.rss,'read_bytes':io.read_bytes,'write_bytes':io.write_bytes,'threads':process.num_threads()})
   except (psutil.NoSuchProcess,psutil.AccessDenied):pass
   time.sleep(.5)
  rc=p.wait()
 state.update(finished=True,returncode=rc,ended_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat());registry.write_text(json.dumps(state,indent=2)+'\n')
 report={'label':a.label,'command':cmd,'returncode':rc,'wall_seconds':time.monotonic()-begin,'deadline_pause_requested':paused,'samples':samples,'peak_rss_bytes_sampled':max((x['rss_bytes'] for x in samples),default=None),'cpu_seconds_last_sample':samples[-1]['cpu_user_s']+samples[-1]['cpu_system_s'] if samples else None};result.write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='samples'}))
 print(log.read_text()[-2000:])
 raise SystemExit(rc)
if __name__=='__main__':main()
