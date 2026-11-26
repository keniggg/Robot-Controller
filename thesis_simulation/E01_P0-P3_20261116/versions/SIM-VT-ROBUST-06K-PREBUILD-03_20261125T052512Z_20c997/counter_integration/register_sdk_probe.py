"""Launch only the original pinned no-model loader in a private network and PID namespace."""
import hashlib,json,os,subprocess
from pathlib import Path
D=Path(__file__).resolve().parent
def main():
    O=D/'sdk_zero_only';O.mkdir(exist_ok=False)
    rows=json.loads((D/'consumed_inputs.json').read_text());r=next(x for x in rows if x['path'].endswith('/frozen_probe'))
    probe=Path(r['path'])
    assert hashlib.sha256(probe.read_bytes()).hexdigest()==r['sha256']=='ce70e77d75b55bf3dd414b9ff82d6d86bdeec13e09e47acc43535452535a7b69'
    # Preserve literal source and imported symbol list of dlopen-only program.
    imports=subprocess.check_output(['nm','-Du',str(probe)],text=True)
    assert 'dlopen' in imports and 'mj_' not in imports and 'dlsym' not in imports
    (O/'imports.txt').write_text(imports)
    argv=['/usr/bin/bwrap','--die-with-parent','--unshare-net','--unshare-pid','--ro-bind','/','/','--dev','/dev','--proc','/proc',
     '--bind',str(O),str(O),'--chdir',str(O),'--','/usr/bin/gdb','-batch','-nx','-q','-iex','set auto-load off',
     '-ex','set disable-randomization off','-ex','source '+str(D/'sdk_zero_register.py'),str(probe)]
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',LC_ALL='C.UTF-8',K03_CODE=str(D),DEBUGINFOD_URLS='',PYTHONDONTWRITEBYTECODE='1')
    run=subprocess.run(argv,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=16)
    (O/'gdb.log').write_text(run.stdout)
    q=json.loads((O/'receipt.json').read_text());assert q['status']=='REGISTERED_ZERO_BUDGET',q
    print(q['status'],len(q['registered']),q['hits'])
if __name__=='__main__':main()
