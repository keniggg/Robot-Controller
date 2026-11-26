"""REQUAL-01. One new compiler invocation only. Register final ELF against actual SDK before spending."""
import argparse,hashlib,json,os,sys,subprocess,time,signal,tempfile
from pathlib import Path
from datetime import datetime,timezone
B=Path(__file__).resolve().parent; D=B.parent; V=D.parent
P2=V/'SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29'
F=json.loads((P2/'SOURCE_FREEZE_FINAL.json').read_text())
tool=json.loads((P2/'BUILD_TOOLCHAIN_IDENTITY.json').read_text())
libs=tool['identity']['linked_runtime_objects'][1:]
sdk=Path(libs[0]['realpath']); inputs=P2/'freeze_env/inputs'
ap=argparse.ArgumentParser();ap.add_argument('mode',choices=('prepare','probe','compile'));opt=ap.parse_args()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,v):
 with p.open('x') as f:json.dump(v,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def require(x,m):
 if not x:raise RuntimeError(m)
def stamp():return datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
elf=B/'compiler'
cfgfile=B/'config.json'
if opt.mode=='prepare':
 require(not cfgfile.exists() and not elf.exists(),'toolchain already prepared')
 cmd=['/usr/bin/gcc','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-std=gnu11','-O0','-g','-fno-omit-frame-pointer','-fstack-protector-strong','-Wl,-z,relro,-z,now','-I'+str(sdk.parent/'include'),'-o',str(elf),str(B/'compiler.c'),'-L'+str(sdk.parent),'-Wl,-rpath,'+str(sdk.parent),'-l:libmujoco.so.3.2.3']
 proc=subprocess.run(cmd,capture_output=True,text=True)
 save(B/('worker_build_'+stamp()+'.json'),{'command':cmd,'code':proc.returncode,'stdout':proc.stdout,'stderr':proc.stderr})
 require(proc.returncode==0,proc.stderr);elf.chmod(0o555)
 symbols={}
 for line in subprocess.check_output(['nm','-an',str(sdk)],text=True).splitlines():
  x=line.split(); 
  if len(x)==3:symbols[x[2]]=int(x[0],16)
 offsets={key:symbols[key] for key in ('mj_loadXML','mj_compile','mj_loadModel','mj_parseXML','mj_step','mj_step1','mj_step2','mj_stepSkip','mj_Euler','mj_EulerSkip','mj_RungeKutta','mj_implicit','mj_implicitSkip','mj_advance','mj_makeRawData','mj_deleteData','mj_setLengthRange','mj_forward','mj_forwardSkip','mj_fwdPosition','mj_kinematics','mj_saveModel')}
 offsets.update(CxxCompile=symbols['_ZN8mjCModel7CompileEPK6mjVFS_PP8mjModel_'],TryCompile=symbols['_ZN8mjCModel10TryCompileERP8mjModel_RP7mjData_PK6mjVFS_'],alloc_call=0x2cf526,alloc_return=0x2cf52b,step_call=0x2cf55f,step_return=0x2cf564,free_call=0x2cf568,free_return=0x2cf56d)
 actual={str(elf):sha(elf)}
 for r in libs:require(sha(r['realpath'])==r['sha256'],r['realpath']);actual[r['realpath']]=r['sha256']
 input_hashes=F['canonical_source_recipe']['bench_inputs'];require(len(input_hashes)==11 and set(input_hashes)==set(str(p.relative_to(inputs)) for p in inputs.rglob('*') if p.is_file()),'input count')
 for name,h in input_hashes.items():require(sha(inputs/name)==h,name)
 hooks=sha(B/'observer.py')
 save(cfgfile,{'maps':actual,'offsets':offsets,'inputs':str(inputs),'input_hashes':input_hashes,'sdk':str(sdk),'model_out':str(D/'model'),'time_offset':161616,'host_net':os.readlink('/proc/self/ns/net'),'timeout_seconds':240,'observer_sha256':hooks,'source_sha256':sha(B/'compiler.c'),'allocation_scope':'TryCompile source step call/return/destruction only; other no-step compiler allocations logged','xml':F['xml_sha256'],'source_recipe':F['source_recipe_sha256']})
 sys.exit(0)
cfg=json.loads(cfgfile.read_text())
for f,h in cfg['maps'].items():require(sha(f)==h,f)
for f,h in cfg['input_hashes'].items():require(sha(inputs/f)==h,f)
require(sha(B/'observer.py')==cfg['observer_sha256'],'observer changed')
if opt.mode=='compile':
 ok=json.loads((B/'latest_probe_pass.json').read_text())
 require(ok['config_sha256']==sha(cfgfile) and ok['observer_sha256']==sha(B/'observer.py') and ok['worker_sha256']==sha(elf),'no exact final no-model precheck')
 require(not (D/'model/new_stop_bench.mjb').exists(),'existing output refused')
raw=B/(opt.mode+'_'+stamp());raw.mkdir()
if opt.mode=='compile':
 save(B/'isolation_once_spent.json',{'domain':'new user project build, maximum one attempt','started_utc':stamp(),'trial':raw.name,'config_sha256':sha(cfgfile),'previous_build_06K':'remains NOT_FOUND/0'})
 dirfd=os.open(B,os.O_DIRECTORY|os.O_RDONLY);os.fsync(dirfd);os.close(dirfd)
args=[opt.mode,str(inputs/'model.xml'),str(D/'model/new_stop_bench.mjb'),str(raw/'allow_single_entry.json'),str(raw/'worker.log')]
bau=['/usr/bin/bwrap','--die-with-parent','--unshare-pid','--unshare-ipc','--unshare-net','--ro-bind','/','/','--dev','/dev','--proc','/proc','--ro-bind',str(inputs),str(inputs),'--ro-bind',str(sdk),str(sdk),'--ro-bind',str(B),str(B),'--bind',str(raw),str(raw),'--bind',str(D/'model'),str(D/'model'),'--chdir',str(raw),'--','/usr/bin/gdb','-nx','-q','-batch','-iex','set auto-load off','-ex','source '+str(B/'observer.py'),'--args',str(elf),*args]
env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','LC_ALL':'C.UTF-8','HOME':'/nonexistent','PYTHONDONTWRITEBYTECODE':'1','REQUAL_CONFIG':str(cfgfile),'REQUAL_RAW':str(raw),'REQUAL_MODE':opt.mode}
start=time.monotonic_ns()
with (raw/'gdb.log').open('xb') as f:
 p=subprocess.Popen(bau,stdout=f,stderr=subprocess.STDOUT,env=env,start_new_session=True)
 try:rc=p.wait(timeout=cfg['timeout_seconds']);timeout=False
 except subprocess.TimeoutExpired:
  timeout=True;os.killpg(p.pid,signal.SIGKILL);rc=p.wait()
log={'command':bau,'env':env,'config_sha256':sha(cfgfile),'observer_sha256':sha(B/'observer.py'),'worker_sha256':sha(elf),'exit_code':rc,'timed_out':timeout,'wall_elapsed_ms':(time.monotonic_ns()-start)/1e6,'raw_dir':str(raw)}
save(raw/'outer.json',log)
r=json.loads((raw/'receipt.json').read_text()) if (raw/'receipt.json').is_file() else {}
print(json.dumps({'mode':opt.mode,'path':str(raw),'rc':rc,'result':r},ensure_ascii=False))
require(rc==0 and r.get('status')=='PASS' and not timeout,str(raw/'gdb.log'))
if opt.mode=='probe':save(B/'latest_probe_pass.json',log)
else:
 out=D/'model/new_stop_bench.mjb'
 save(D/'model/identity.json',{'bytes':out.stat().st_size,'sha256':sha(out),'independent_readback_sha256':subprocess.check_output(['/usr/bin/sha256sum',str(out)],text=True).split()[0],'MJB_closed_fsync':True,'new_rebuild_only':True,'historical_expected_sha256':'d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645','model':str(out),'isolated_compiler_sha256':sha(elf),'source_recipe_sha256':cfg['source_recipe'],'sdk_sha256':sha(sdk),'source_mapping':cfg['input_hashes'],'real_build_receipt':str(raw/'receipt.json'),'build_wall_ms':log['wall_elapsed_ms']})
