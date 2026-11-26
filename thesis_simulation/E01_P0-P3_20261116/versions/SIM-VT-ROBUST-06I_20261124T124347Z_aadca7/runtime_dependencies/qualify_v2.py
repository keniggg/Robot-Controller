"""06I loader guard qualification. Runs only an inert fixture before the guarded ELF observations."""
import json
import os
import resource
import signal
import subprocess
import sys
from pathlib import Path

import audit as a

def main():
    if not __debug__ or Path('/etc/ld.so.preload').exists():
        raise RuntimeError('Unqualified loader configuration')
    if int(Path('/proc/self/personality').read_text().strip(),16) & 0x0400000:
        raise RuntimeError('READ_IMPLIES_EXEC is active')
    manifest=json.loads(a.M.read_bytes())
    if a.dig(a.M)!='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a':
        raise RuntimeError('Changed signed manifest')
    builds=[a.H/config['path'] for config in manifest['native_builds'].values()]
    paths=[Path(p) for p in manifest['dependencies'] if not p.endswith('.py')]+builds
    loader=[p for p in paths if p.name=='ld-2.31.so'][0]
    facts={}
    for p in paths:
        key=manifest['dependencies'].get(str(p)) if p not in builds else manifest['members'][str(p.relative_to(a.H))]
        if p.resolve(strict=True)!=p or a.dig(p)!=key:
            raise RuntimeError('Changed original: '+str(p))
        meta=a.elf(p)
        dynamic=a.textcmd(['readelf','-W','-d',str(p)])
        if any(k in dynamic for k in ('(AUDIT)','(DEPAUDIT)','(FILTER)','(AUXILIARY)','TEXTREL')):
            raise RuntimeError('Unqualified alternate loading semantics: '+str(p))
        protected = p in builds or p.name.startswith(('libmujoco.so','libfcl.so'))
        if protected and (meta['ifunc_definitions'] or meta['irelative'] or meta['initfirst']):
            raise RuntimeError('Unexpected relocation or preinit user code in protected binaries')
        if not protected and meta['engine_imports']:
            raise RuntimeError('External dependency imports simulation API')
        if meta['initfirst'] and p.name!='libpthread-2.31.so':
            raise RuntimeError('Unexpected INITFIRST')
        facts[str(p)]={'sha256':key,'protected':protected,'ifunc_definitions':len(meta['ifunc_definitions']),
            'irelative':meta['irelative'],'initfirst':meta['initfirst'],'imports_engine_functions':len(meta['engine_imports'])}
    if [p for p,f in facts.items() if not f['protected'] and (f['ifunc_definitions'] or f['irelative']) and Path(p).name not in ('libm-2.31.so','libc-2.31.so')]:
        raise RuntimeError('Additional IFUNC owner')
    where=a.R/'relocation_fixture_v2'
    where.mkdir(exist_ok=False)
    guard=where/'guard.so'
    ds=where/'fixture_dso.so'
    probe=where/'observe'
    def run(args,**opts):
        return subprocess.run([str(p) for p in args],cwd=where,env=a.BASE_ENV,check=True,**opts)
    run(['gcc','-std=c11','-fPIC','-shared','-O2','-Wl,-z,now',a.R/'nx_audit.c','-o',guard])
    run(['gcc','-std=c11','-fPIC','-shared','-O2','-Wl,-z,now',a.R/'early_resolver_fixture_v2.c','-o',ds])
    run(['gcc','-std=c11','-O2','-Wl,-z,now','-Wl,--no-as-needed',a.R/'maps_preinit.c',ds,'-ldl','-o',probe])
    abi=a.textcmd(['readelf','-W','-r',str(ds)])
    sym=a.textcmd(['readelf','-W','--dyn-syms',str(ds)])
    if 'resolver_canary' not in abi or not any('IFUNC' in bit and 'resolver_canary' in bit for bit in sym.splitlines()):
        raise RuntimeError('Missing IFUNC canary relocation')
    def core_off():resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    def child(env):
        return subprocess.run([str(probe)],env=env,cwd=where,capture_output=True,timeout=5,preexec_fn=core_off).returncode
    unguarded=child(a.BASE_ENV)
    guarded=child(dict(a.BASE_ENV,LD_AUDIT=str(guard)))
    if unguarded!=81 or guarded!=-signal.SIGSEGV or (where/'proc.maps').exists():
        raise RuntimeError('Early IFUNC protection did not qualify')
    a.put(where/'receipt.json',{'fixture_only':True,'release_candidate_and_mujoco_absent':True,
        'loader':str(loader),'loader_sha256':a.dig(loader),'loader_package':a.sysversion(loader),
        'controlled_env':a.BASE_ENV,'preload_file_absent':True,'read_implies_exec':False,
        'static_executables_checked_before_any_target_witness':facts,
        'control_exit':unguarded,'guarded_signal':-guarded,'core_dumps_allowed':False,
        'interpretation':'Controlled resolver was reached in unguarded process; read-only text faulted before resolver executed in guarded process. Neither process used any simulator library.',
        'sources':['https://raw.githubusercontent.com/bminor/glibc/release/2.31/master/elf/dl-load.c#L1299-L1312','https://raw.githubusercontent.com/bminor/glibc/release/2.31/master/elf/rtld.c#L1666-L1674','https://raw.githubusercontent.com/bminor/glibc/release/2.31/master/elf/rtld.c#L2090-L2106']})
    # The subsequent original tests capture the normal harmless constructor-only
    # canary first, then each protected pinned DSO in a separate process.
    a.main()

if __name__=='__main__':main()
