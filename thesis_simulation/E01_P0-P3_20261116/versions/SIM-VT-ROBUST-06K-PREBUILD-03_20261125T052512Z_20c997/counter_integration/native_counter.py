"""Parent API for a single, pinned *no-model* inferior. No path accepts a real build."""
import hashlib,json,os,secrets,selectors,signal,subprocess,time
from pathlib import Path
D=Path(__file__).resolve().parent
CASES={'normal':'n','noreg':'n','missing_site':'n','unknown':'u','main':'m','reallocate':'d','second':'s','lost_return':'n','crash':'c'}

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def put(p,value):
 with p.open('x') as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def host_child(root,payload,elf):
 stack=[root];matches=[]
 while stack:
    pid=stack.pop();p=Path('/proc')/str(pid)
    try:
       stack.extend(map(int,(p/'task'/str(pid)/'children').read_text().split()))
       tick=int((p/'stat').read_text().rsplit(')',1)[1].split()[19])
       if tick!=payload['start_ticks'] or (p/'ns/pid').stat().st_ino!=payload['pid_ns_inode']:continue
       if (p/'exe').resolve()!=elf or sha(p/'exe')!=payload['exe_sha256']:continue
       nspid=next(x for x in (p/'status').read_text().splitlines() if x.startswith('NSpid:'))
       if int(nspid.split()[-1])!=payload['pid']:continue
       maps=(p/'maps').read_text()
       if any(x in maps for x in ('libmujoco','libroscpp','librealsense')):raise RuntimeError('UNEXPECTED_DSO')
       matches.append((pid,maps))
    except (FileNotFoundError,ProcessLookupError):continue
 if len(matches)!=1:raise RuntimeError('HOST_IDENTITY_NOT_UNIQUE')
 return matches[0]
def run_fixture(case,output_dir,callback,*,strict_child=False):
 if type(strict_child) is not bool:raise ValueError("INVALID_CHILD_PROOF_POLICY")
 if case not in CASES:raise ValueError('UNKNOWN_NO_MODEL_CASE')
 out=Path(output_dir).resolve();out.mkdir(parents=True,exist_ok=True)
 (out/'attempt_used').open('x').close()
 profile=json.loads((D/'profile.json').read_text()); elf=(D/'build/register_fixture').resolve()
 if sha(elf)!=profile['fixture_sha256']:raise ValueError('FIXTURE_ELF_MISMATCH')
 challenge=secrets.token_hex(24)
 env={'LANG':'C.UTF-8','LC_ALL':'C.UTF-8','PATH':'/usr/bin:/bin','DEBUGINFOD_URLS':'',
      'K03_CODE':str(D),'K03_CASE':case,'K03_REQUIRE_CHILD_PROOF':'1' if strict_child else '0','K03_CHALLENGE':challenge,'PYTHONDONTWRITEBYTECODE':'1'}
 command=['/usr/bin/bwrap','--die-with-parent','--unshare-net','--unshare-pid','--ro-bind','/','/',
       '--dev','/dev','--proc','/proc','--bind',str(out),str(out),'--chdir',str(out),'--',
       '/usr/bin/gdb','-batch','-nx','-q','-iex','set auto-load off','-ex','set disable-randomization off',
       '-ex','set pagination off','-ex','set args '+CASES[case],'-ex','source '+str(D/'observe_inferior.py'),str(elf)]
 seq=0;err=None;last_tid=None;any_entry=False;base=time.monotonic()
 with (out/'debugger.log').open('xb') as log,(out/'protocol.jsonl').open('x') as journal:
    child=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,env=env,start_new_session=True,bufsize=0)
    sel=selectors.DefaultSelector()
    sel.register(child.stdout,selectors.EVENT_READ)
    buf=b''
    try:
       while True:
          remaining=20-(time.monotonic()-base)
          if remaining<=0 or not sel.select(remaining):raise TimeoutError('OBSERVER_EVENT_TIMEOUT')
          part=os.read(child.stdout.fileno(),65536)
          if not part:break
          log.write(part);log.flush();buf+=part
          while b'\n' in buf:
             line,buf=buf.split(b'\n',1)
             if not line.startswith(b'K03OBS '):continue
             p=json.loads(line[7:]);seq+=1
             if p['seq']!=seq or p['challenge']!=challenge:raise RuntimeError('BAD_OBSERVER_SEQUENCE')
             kind=p['kind'];payload=p['payload']
             if kind in ('READY','FINAL_CHECK'):
                host,maps=host_child(child.pid,payload,elf);payload.update(host_pid=host)
                (out/(kind+'.maps')).write_text(maps);payload['maps_sha256']=sha(out/(kind+'.maps'))
                if last_tid and last_tid!=host:raise RuntimeError('INFERIOR_REPLACED')
                last_tid=host
             else:payload['host_pid']=last_tid
             if kind=='STEP_ENTRY':any_entry=True
             answer=callback(kind,payload)
             if not isinstance(answer,dict) or answer.get('ok') is not True:raise RuntimeError('PARENT_DENIED_'+kind)
             ack={**answer,'seq':seq,'challenge':challenge}
             journal.write(json.dumps({'kind':kind,'payload':payload,'ack':ack},sort_keys=True,allow_nan=False)+'\n')
             journal.flush();os.fsync(journal.fileno())
             child.stdin.write(json.dumps(ack).encode()+b'\n');child.stdin.flush()
       rc=child.wait(timeout=3)
    except BaseException as exc:
       err=repr(exc)
       try:os.killpg(child.pid,signal.SIGKILL)
       except ProcessLookupError:pass
       rc=child.wait(timeout=4)
    finally:
       child.stdin.close();child.stdout.close();sel.close()
 rp=out/'observer_receipt.json'
 if rp.is_file():receipt=json.loads(rp.read_text())
 else:receipt=dict(status='OUTCOME_UNKNOWN' if any_entry else 'BLOCKED',reason='MISSING_OBSERVER_EXIT',child_exit=None,
           body_stops=None,admitted_entries=None,normal_returns=None,reservation_id=None,actual_mj_step=0)
 receipt.update(observer_exit=rc,transport_error=err,host_pid=last_tid,challenge=challenge)
 if err or rc:receipt['status']='OUTCOME_UNKNOWN' if any_entry else 'BLOCKED'
 put(out/'callback_receipt.json',receipt)
 return receipt
