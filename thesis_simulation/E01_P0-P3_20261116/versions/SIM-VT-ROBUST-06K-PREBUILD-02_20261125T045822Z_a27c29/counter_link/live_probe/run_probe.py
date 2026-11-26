"""Run standalone GDB fixture checks in a new directory. No SDK links or imports."""
import argparse, hashlib, json, os, re, subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def text(args):return subprocess.check_output(args,text=True)
def dump(path,obj):path.write_text(json.dumps(obj,indent=2)+'\n')
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    out=parser.parse_args().out.resolve()
    out.mkdir(exist_ok=False)
    elf=out/'register_fixture'
    cc='/usr/bin/x86_64-linux-gnu-gcc-9'
    args=[cc,'-std=c11','-g','-Wall','-Wextra','-Werror','-no-pie','-fno-omit-frame-pointer','-fno-inline','-O0',str(HERE/'register_fixture.c'),'-o',str(elf)]
    subprocess.run(args,check=True)
    sym=text(['nm','-S',str(elf)])
    asm=text(['objdump','-dw','--disassemble=test_caller',str(elf)])
    imports=text(['nm','-Du',str(elf)])
    needed=text(['readelf','-dW',str(elf)])
    assert not any(t in imports+needed for t in ('mj_step','mj_load','mj_compile','dlopen','dlsym','libmujoco'))
    sites={}
    for key,name in [('begin','phase_begin'),('end','phase_end'),('step_body','test_edge'),('primary','primary')]:
        m=re.search(r'^([0-9a-f]+) ([0-9a-f]+) [a-zA-Z] '+name+'$',sym,re.M)
        sites[key]=int(m[1],16)
        if key=='step_body':sites['step_end']=sites[key]+int(m[2],16)
    for key,name in [('alloc','register_tmp'),('step','test_edge'),('free','release_tmp')]:
        rec=re.findall(r'^\s*([0-9a-f]+):[^\n]*\bcallq?\s+[0-9a-f]+ <'+name+r'>\s*\n\s*([0-9a-f]+):',asm,re.M)
        assert len(rec)==1
        sites[key+'_call'], sites[key+'_return']=map(lambda x:int(x,16),rec[0])
    (out/'caller.asm.txt').write_text(asm)
    dump(out/'pins.json',dict(elf=sha(elf),source=sha(HERE/'register_fixture.c'),
         observer=sha(HERE/'observe_probe.py'),edge=sha(HERE.parent/'edge_machine.py'),compiler=sha(Path(cc)),
         gdb=sha(Path('/usr/bin/gdb')),sites=sites,needed=needed,imports=imports,argv=args))
    table=[]
    for case,expect in [('normal',('CLOSED',1,1,1)),('second',('BLOCKED',2,1,1)),('unknown',('BLOCKED',1,0,0)),('crash',('OUTCOME_UNKNOWN',1,1,0))]:
        d=out/case;d.mkdir()
        env={'LANG':'C.UTF-8','LC_ALL':'C.UTF-8','DEBUGINFOD_URLS':'','PATH':'/usr/bin:/bin','COUNTER_FIXTURE_OUT':str(d),'COUNTER_FIXTURE_SOURCE':str(HERE),'PYTHONDONTWRITEBYTECODE':'1'}
        command=['/usr/bin/gdb','-batch','-nx','-q','-iex','set auto-load off','-ex','set debuginfod enabled off',
                 '-ex','set disable-randomization off','-ex','set pagination off','-ex','set args '+case,
                 '-ex','source '+str(HERE/'observe_probe.py'), str(elf)]
        isolated=['/usr/bin/bwrap','--die-with-parent','--unshare-net','--unshare-pid','--ro-bind','/','/','--dev','/dev','--proc','/proc','--bind',str(d),str(d),'--',*command]
        r=subprocess.run(isolated,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=15)
        (d/'gdb.log').write_text(r.stdout)
        observed=json.loads((d/'receipt.json').read_text())
        actual=tuple(observed[k] for k in ('status','body_stops','fixture_reservations','matched_returns'))
        table.append(dict(case=case,expected=expect,observed=observed,passed=actual==expect))
    dump(out/'receipt.json',dict(scope='SDK-free debugger-level native process observation only',cases=table))
    assert all(c['passed'] for c in table)
if __name__=='__main__': main()
