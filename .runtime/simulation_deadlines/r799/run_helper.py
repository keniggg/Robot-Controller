"""Start one bounded campaign helper, inheriting the explicit pause deadline."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--helper',type=Path,required=True);p.add_argument('--name',required=True);p.add_argument('--max-sec',type=int,required=True);a=p.parse_args()
c=json.loads(Path(__file__).with_name('request.json').read_text());root=Path(c['root']);out=Path(c['output'])
if not a.name.replace('-','').replace('_','').isalnum():raise ValueError('simple unique helper name required')
remaining=c['deadline_epoch_sec']-time.time()
if remaining<=0:raise RuntimeError('user pause deadline reached; no new experiment permitted')
pause=root/'checkpoint/PAUSED.json'
if pause.exists() and pause.stat().st_mtime>=c['deadline_epoch_sec']-1:raise RuntimeError('user deadline pause is latched')
mount=Path(c['mount']);uuid=Path('/dev/disk/by-uuid')/c['uuid']
if not mount.is_mount() or mount.stat().st_dev!=c['device'] or uuid.stat().st_rdev!=c['device']:raise RuntimeError('selected SSD unavailable; no fallback')
source=a.helper.resolve(strict=True);dest=out/'helpers'/(a.name+'.py');raw=source.read_bytes()
with dest.open('xb') as f:f.write(raw)
assert dest.read_bytes()==raw
unit='simulation-campaign-r799-'+a.name
argv=['systemd-run','--user','--collect','--wait','--pipe','--unit='+unit,'--property=WorkingDirectory='+c['workspace'],'--property=RuntimeMaxSec='+str(min(a.max_sec,max(1,int(remaining)))),'--property=TimeoutStopSec=15','--property=KillSignal=SIGINT',sys.executable,'-B',str(dest)]
receipt=out/(a.name+'_launch.json');receipt.write_text(json.dumps(dict(source=str(source),installed=str(dest),sha256=hashlib.sha256(raw).hexdigest(),unit=unit,argv=argv,deadline_utc=c['deadline_utc'],remaining_sec=remaining),ensure_ascii=False,indent=2))
r=subprocess.run(argv);(out/(a.name+'_exit.json')).write_text(json.dumps(dict(returncode=r.returncode,ended_utc_epoch=time.time())))
raise SystemExit(r.returncode)
