"""Build a no-model isolation probe and a *non-linkable* prospective model-worker object.
The runnable target has no model or integration entry. Input fds are sealed snapshots.
"""
import csv
import fcntl
import hashlib
import json
import os
import platform
import shutil
import subprocess as sp
from contextlib import ExitStack
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'build_isolation'
ORIG=ROOT.parent/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco'
TESTS=ROOT/'tests/isolation'
TESTS.mkdir(parents=True,exist_ok=True)
ATTEMPT=next(TESTS/f'attempt_{i:02d}' for i in range(1,100) if not (TESTS/f'attempt_{i:02d}').exists())
ATTEMPT.mkdir()
OUT=ATTEMPT/'private_output'
OUT.mkdir(mode=0o700)
LIB_HASH='78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
MATH_HASH='a0e70f48f02a399e8dd37f861a99e226c285a9daf50a25d19fff7ccf18b97f9c'
sha=lambda raw:hashlib.sha256(raw).hexdigest()
def record(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def info(path):
    p=Path(path);raw=p.read_bytes()
    return dict(path=str(p),realpath=str(p.resolve()),bytes=len(raw),sha256=sha(raw))
def output(*args):
    return sp.check_output(args,text=True).strip()
def pins_from_source():
    return json.loads((ROOT/'source_freeze/model_input_identity.json').read_text())['recipe']['bench_inputs']
def sealed_fd(raw,dest):
    fd=os.memfd_create('k06-'+Path(dest).name,os.MFD_ALLOW_SEALING|os.MFD_CLOEXEC)
    with os.fdopen(os.dup(fd),'wb') as f:
        f.write(raw)
    os.fchmod(fd,0o555 if dest.startswith(('/app/','/lib','/sdk/')) else 0o444)
    mask=fcntl.F_SEAL_SEAL|fcntl.F_SEAL_SHRINK|fcntl.F_SEAL_GROW|fcntl.F_SEAL_WRITE
    fcntl.fcntl(fd,fcntl.F_ADD_SEALS,mask)
    assert fcntl.fcntl(fd,fcntl.F_GET_SEALS)&mask==mask
    os.lseek(fd,0,os.SEEK_SET)
    return fd
def main():
    cc=Path(shutil.which('gcc'));bwrap=Path(shutil.which('bwrap'))
    flags=['-std=c11','-O1','-g','-fno-omit-frame-pointer','-fno-fast-math','-ffp-contract=off','-Wall','-Wextra','-Werror','-I'+str(ORIG/'include')]
    source=BUILD/'build_only_worker.c';worker=BUILD/'no_model_smoke';future=BUILD/'prospective_worker.o'
    jobs=[[str(cc),*flags,str(source),'-Wl,-z,relro,-z,now','-rdynamic','-ldl','-lm','-o',str(worker)],
          [str(cc),*flags,'-DK06_BUILD_OBJECT_ONLY','-c',str(source),'-o',str(future)]]
    for num,cmd in enumerate(jobs):
        run=sp.run(cmd,capture_output=True,text=True)
        record(ATTEMPT/f'compiler_{num}.json',dict(command=cmd,exit=run.returncode,out=run.stdout,err=run.stderr))
        run.check_returncode()
    sdk=ORIG/'libmujoco.so.3.2.3';syslib=Path('/lib/x86_64-linux-gnu')
    assert info(sdk)['sha256']==LIB_HASH and info(syslib/'libm.so.6')['sha256']==MATH_HASH
    sources=[('/app/no_model_smoke',worker,None),('/sdk/libmujoco.so.3.2.3',sdk,LIB_HASH),('/lib64/ld-linux-x86-64.so.2',syslib/'ld-linux-x86-64.so.2',None)]
    for lib in ['libdl.so.2','libm.so.6','libc.so.6','libpthread.so.0','ld-linux-x86-64.so.2']:
        sources.append(('/lib/x86_64-linux-gnu/'+lib,syslib/lib,MATH_HASH if lib=='libm.so.6' else None))
    inputs=ROOT/'source_freeze/reproduced/model_sources/qualified_inputs'
    for rel,pin in pins_from_source().items():
        sources.append(('/inputs/'+rel,inputs/rel,pin))
    base=[str(bwrap),'--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL',
          '--dir','/lib','--dir','/lib/x86_64-linux-gnu','--dir','/lib64','--dir','/sdk','--dir','/app','--dir','/inputs','--dir','/inputs/assets',
          '--bind',str(OUT),'/output']
    binds=[]
    with ExitStack() as stack:
        fds=[]
        args=list(base)
        for dest,path,pin in sources:
            raw=path.read_bytes()
            if pin and sha(raw)!=pin:raise ValueError(str(path))
            fd=sealed_fd(raw,dest); stack.callback(os.close,fd)
            binds.append(dict(guest_path=dest,host_path=str(path),realpath=str(path.resolve()),bytes=len(raw),sha256=sha(raw),
                fd_seals='SEAL|SHRINK|GROW|WRITE',parent_source_pin=pin))
            if dest=='/app/no_model_smoke' or dest=='/lib64/ld-linux-x86-64.so.2':
                # bwrap 0.4 resolves --ro-bind-fd through procfs and cannot open deleted memfd paths.
                staged=ATTEMPT/(sha(raw)+'.elf')
                if not staged.exists():
                    staged.write_bytes(raw)
                    staged.chmod(0o555)
                assert sha(staged.read_bytes())==sha(raw)
                binds[-1]['mount_implementation']='dedicated 0555 exact-byte file; kernel read-only bind; recheck after child exit'
                args.extend(['--ro-bind',str(staged),dest])
            else:
                fds.append(fd)
                binds[-1]['mount_implementation']='sealed memfd copied into private read-only bind'
                args.extend(['--ro-bind-data',str(fd),dest])
        args.extend(['--remount-ro','/','--chdir','/','--','/app/no_model_smoke'])
        result=sp.run(args,cwd=BUILD,env={'LC_ALL':'C'},stdin=sp.DEVNULL,pass_fds=fds,capture_output=True,text=True,timeout=40)
    record(ATTEMPT/'smoke_receipt.json',dict(exit=result.returncode,stdout=result.stdout,stderr=result.stderr,
        stages='new private namespaces; deny-by-default worker seccomp; load fixed DSO; version/FP/environment probes only',
        model_api_calls=0,real_step_calls=0,formal_trials=0,files_bound=binds,bwrap_args=args,output_path=str(OUT)))
    for staged in ATTEMPT.glob('*.elf'):
        assert sha(staged.read_bytes())==staged.stem
    result.check_returncode()
    event=json.loads(result.stdout)
    assert event['version']==323 and event['socket_unix_denied'] and event['input_ro'] and event['extra_fds']==0
    binary_strings=output('strings','-a',str(worker)).splitlines()
    # DWARF symbol declarations for unused APIs are not entry points; check exact dlsym-string values and symbols.
    forbidden={'mj_loadXML','mj_parseXML','mj_compile','mj_saveModel','mj_makeData','mj_step','mj_step1','mj_step2'}
    assert not (set(binary_strings)&forbidden)
    unresolved=output('nm','-u',str(future))
    assert 'k06_verified_parent_build_grant_and_live_counter' in unresolved
    cpu_info=Path('/proc/cpuinfo').read_text().split('\n\n')[0]
    cpu={key.strip():value.strip() for line in cpu_info.splitlines() if ':' in line for key,value in [line.split(':',1)]}
    tools={name:info(path) for name,path in [('bwrap',bwrap),('cc',cc),('cc1',output(str(cc),'-print-prog-name=cc1')),('as',shutil.which('as')),('ld',shutil.which('ld'))]}
    ident=dict(architecture=platform.machine(),kernel=platform.release(),cpu={key:cpu.get(key) for key in ['vendor_id','cpu family','model','model name','stepping','microcode','flags']},
       toolchain=tools,compiler=output(str(cc),'--version').splitlines()[0],compiler_target=output(str(cc),'-dumpmachine'),
       invocation=jobs,compiler_flags=flags,libs=binds[:8],header_pins=[info(p) for p in sorted((ORIG/'include/mujoco').glob('*.h'))],
       workers=dict(smoke=info(worker),prospective_object=info(future),source=info(source),seccomp=info(BUILD/'environment_guard.h')),
       inputs=binds[8:],runtime_mj_version=event['version'],runtime_fp=event,
       ldd_not_used=True,elf_header=output('readelf','-h',str(worker)),sdk_dynamic=output('readelf','-d',str(sdk)),
       model_defaults_source='model_structure/expected_from_source.json',future_object_undefined=unresolved,
       boundary='no-model smoke loads pinned SDK and checks version only; positive path remains an unlinked object; no production launcher or model created')
    encoded=json.dumps(ident,sort_keys=True,separators=(',',':')).encode()
    record(BUILD/'environment_identity.json',dict(environment_sha256=sha(encoded),hash_rule='sorted compact ASCII JSON of identity',identity=ident))
    record(BUILD/'isolation_status.json',dict(status='PASS_NO_MODEL_ISOLATION_ONLY',
         smoke_receipt=str((ATTEMPT/'smoke_receipt.json').relative_to(ROOT)),xml_load=0,xml_compile=0,new_mjb=0,mj_step=0,
         sdk_version_query=1,actual_model_builds=0,positive_worker_linkable=False,positive_worker_qualification='requires matching independent approval and actual integrated counter adapter in this isolation',
         original_build_dependencies_unresolved='this pins the current no-model/build-only library closure; no claim to the 19 dependencies of the full historical native executor',
         production_motion_grant=None))
    print('No-model isolation smoke and source-only prospective object passed')
if __name__=='__main__':main()
