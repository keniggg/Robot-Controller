"""Compile two separate, auditable builds. Never loads either library or invokes an ABI entry."""
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
N = Path(__file__).resolve().parent
H = N.parents[1]
G = H.parent/'SIM-VT-ROBUST-06G_20261124T103641Z_0bd430'
G_NATIVE = G/'one_shot_executor/native'
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):
    return json.loads(Path(p).read_text())
def require(test, msg):
    if not test: raise RuntimeError(msg)
def run(args):
    p=subprocess.run([str(x) for x in args],capture_output=True,text=True)
    if p.returncode:raise RuntimeError('command: '+repr(args)+'\n'+p.stderr)
    return p.stdout
def main():
    require(read(H/'audit/input_identity.json')['status']=='PASS','06H P0 identity')
    g=read(G_NATIVE/'build_receipt.json')
    require(all(sha(k)==v for k,v in g['runtime_dependencies'].items()),'runtime libraries differ')
    require(all(sha(G_NATIVE/k)==v for k,v in g['artifacts'].items()),'G native artifacts differ')
    original=g['compiler_commands'][0]; cc=original[0]
    require(sha(cc)==g['compiler_sha256'],'compiler differs')
    # Include path only changes to this new version; same actual frozen old flags and exact dependency set.
    flags=[x.replace(str(G_NATIVE),str(N)) for x in original[1:original.index('-c')]]
    link_template=g['compiler_commands'][-1]
    inputs={p.name:sha(p) for p in sorted(N.iterdir()) if p.is_file() and p.suffix in ('.cpp','.hpp','.map','.py')}
    require((N/'native.cpp').read_text().count('mj_step(')==1,'more than one native call')
    for budget,folder,name in [(0,'zero_budget_build','native_zero.so'),(1,'one_shot_build','native_one.so')]:
        start=time.monotonic_ns()
        out=H/folder
        stems=['native','channel','geometry','receipt']
        commands=[[cc,*flags,'-DROBUST06H_BUDGET='+str(budget),'-c',str(N/(s+'.cpp')),'-o',str(out/(s+'.o'))] for s in stems]
        with ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(run,commands))
        link=[x.replace(str(G_NATIVE/'exports.map'),str(N/'exports.map')) for x in link_template if not x.endswith('.o')]
        insert=next(i for i,x in enumerate(link) if x.endswith('libmujoco.so.3.2.3'))
        link[insert:insert]=[str(out/(s+'.o')) for s in stems]; lib=out/name;link[-1]=str(lib)
        run(link);commands.append(link)
        dumps={}
        for lab,args in [('imports',['nm','-D','--undefined-only']),('exports',['nm','-D','--defined-only']),
                         ('relocations',['readelf','-rW']),('dynamic',['readelf','-dW']),('headers',['readelf','-hW']),
                         ('symbols',['readelf','-sW']),('ldd',['ldd'])]:
            val=run([*args,str(lib)]);(out/(lab+'.txt')).write_text(val);dumps[lab]=val
        dis=run(['objdump','-drwC',str(lib)])
        (out/'disassembly.txt.gz').write_bytes(gzip.compress(dis.encode(),mtime=0))
        lines=dis.splitlines()
        hits=[k for k,line in enumerate(lines) if re.search(r'\bcallq?\s+\w+\s+<mj_step@plt>',line)]
        imp=dumps['imports'].splitlines(); plain={r.split()[-1] for r in imp if r.split()}
        exports=sorted(x.split()[-1] for x in dumps['exports'].splitlines() if x.split())
        expected=sorted(['ng_bind_prepared','ng_budget','ng_commit','ng_restore','ng_close','ng_diagnostics','ng_distances',
                         'ng_environment','ng_error','ng_read','ng_status','ng_stop','ng_times'])
        require(expected==exports,'unexpected ABI')
        require({'mj_loadModel','mj_saveModel','mj_sizeModel'}<=plain,'frozen binary-only model loader')
        require(len(hits)==budget and ('mj_step' in plain)==bool(budget) and
            not ({'mj_step1','mj_step2','mj_Euler','mj_RungeKutta','mj_forward','mj_copyData','mj_loadXML','mj_compile','mj_parseXML','mj_parseXMLString','mj_loadAllPluginLibraries','dlsym','dlopen'}&plain),'integrator call inventory')
        # PLT target must appear solely as the thunk definition and the single direct branch.
        require(sum('<mj_step@plt>' in x for x in lines)==budget*2,'extra reference to step PLT')
        require('not found' not in dumps['ldd'],'unresolved runtime dependency')
        actual={str(Path(x.split()[2]).resolve()):sha(x.split()[2]) for x in dumps['ldd'].splitlines()
                if len(x.split())>2 and x.split()[1]=='=>' and x.split()[2].startswith('/')}
        require(actual==g['runtime_dependencies'],'ldd dependencies changed')
        extent=[]
        for i in hits:
            owner=next(x.strip() for x in reversed(lines[:i]) if re.match(r'^[0-9a-f]+ <.*>:$',x))
            extent.append({'instruction':lines[i].strip(),'function':owner,'excerpt':'\n'.join(lines[i-14:i+10])})
        receipt={'kind':folder,'compiler_budget':budget,'dt_s':.002,'reference_index':0,'elf_sha256':sha(lib),
          'compiler_sha256':sha(cc),'source_files':inputs,'objects':{s+'.o':sha(out/(s+'.o')) for s in stems},
          'compile_commands':commands,'frozen_compiler_flags':flags,'header_hashes':g['headers'],
          'runtime_dependencies':actual,'elf_mj_imports':sorted(v for v in plain if v.startswith('mj')),
          'exports':exports,'direct_mj_step_call_count':len(hits),'direct_call':extent,
          'reservations_issued_by_build':0,'native_code_loaded_by_build':False,'elapsed_ms':(time.monotonic_ns()-start)/1e6}
        (out/'build_receipt.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
        print(folder,budget,sha(lib),flush=True)
if __name__=='__main__':main()
