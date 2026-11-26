"""Run once in a fresh observation directory. No model generation or step entry."""
import argparse,csv,hashlib,json,os,subprocess,sys
from pathlib import Path
R=Path(__file__).resolve().parent;root=R.parent
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def require(test,label):
    if not test:raise ValueError(label)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--model',type=Path,default=root/'model/new_stop_bench.mjb');ap.add_argument('--sha256',required=True);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--capture-only',action='store_true');a=ap.parse_args()
    m=a.model.resolve();d=a.out.resolve();identity=R/'static_probe_identity.json';pins=json.loads(identity.read_bytes())
    require(m.name=='new_stop_bench.mjb' and digest(m)==a.sha256,'new MJB SHA')
    require(not d.exists(),'fresh directory required')
    require(digest(R/'static_probe')==pins['exe'],'observer binary')
    for p,h in pins['linked_dependencies'].items():
        require(digest(Path(p))==h,'installed linked dependency '+p)
    for item in json.loads((R/'input_provenance.json').read_bytes()):
        require(digest(root/item['local'])==item['sha256'],'pinned basis '+item['local'])
    d.mkdir(parents=True);empty=d/'empty';empty.mkdir()
    command=['/usr/bin/bwrap','--die-with-parent','--unshare-all','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(root),str(root),'--ro-bind',str(m),str(m),'--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--bind',str(d),str(d),'--chdir',str(d),'/usr/bin/gdb','-nx','-nh','-batch','-ex','set auto-load off','-ex','set pagination off','-ex','set confirm off','-ex','set debuginfod enabled off','-ex','set disable-randomization off','-ex','start','-ex','source '+str(R/'static_trace.py'),'--args',str(R/'static_probe'),str(m),str(R/'basis/initial.bin'),str(d)]
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',HOME='/tmp',RQ_STATIC_OUTPUT=str(d),RQ_STATIC_IDENTITY=str(identity))
    (d/'request.json').write_text(json.dumps(dict(new_mjb_sha256=a.sha256,bytes=m.stat().st_size,observer_sha256=pins['exe'],gdb_script_sha256=digest(R/'static_trace.py'),command=command,xml_budget=0,step_budget=0),indent=2))
    with (d/'debugger.log').open('xb') as log:
        ret=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,env=env,stdin=subprocess.DEVNULL,timeout=135)
    events=[json.loads(s) for s in (d/'calls.jsonl').read_bytes().splitlines()] if (d/'calls.jsonl').exists() else []
    from collections import Counter
    counts=Counter(e['name'] for e in events if e['kind']=='entry')
    (d/'call_counts.json').write_text(json.dumps(dict(entries=dict(counts),normal_exit=bool(events and events[-1].get('kind')=='exited' and events[-1].get('exit_code')==0),returncode=ret.returncode,events_sha256=digest(d/'calls.jsonl') if events else None),indent=2)+'\n')
    require(ret.returncode==0 and events[-1].get('kind')=='exited','observer exited early: '+str(ret.returncode))
    require(all(counts[k]==v for k,v in dict(mj_loadModel=1,mj_makeData=2,mj_setState=1,mj_forward=1,fcl_distance=85,fcl_collide=85,mj_step=0,mj_loadXML=0).items()),'actual call counts')
    if not a.capture_only:subprocess.run([sys.executable,'-B',str(R/'readback.py'),str(d)],check=True)
if __name__=='__main__':main()
