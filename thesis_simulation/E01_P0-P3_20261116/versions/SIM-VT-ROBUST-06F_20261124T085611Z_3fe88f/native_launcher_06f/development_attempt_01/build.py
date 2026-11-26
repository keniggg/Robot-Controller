from common import *
import contextlib,shutil,subprocess,io
import numpy as np
def run(a):return subprocess.run(a,text=True,capture_output=True,check=True,env=env()).stdout.strip()
def main():
    exe=Path(shutil.which('g++')).resolve();flags=['-std=c++17','-O2','-fPIC','-shared','-fvisibility=hidden','-fno-fast-math','-ffp-contract=off','-frounding-math','-Wl,-z,defs','-Wl,-z,relro','-Wl,-z,now']
    sh=N/'readonly.so'
    if sh.exists():raise FileExistsError(sh)
    args=[str(exe),*flags,'-I'+str(MJ/'include'),str(N/'readonly.cpp'),str(LIB),'-Wl,-rpath,'+str(MJ),'-o',str(sh)]
    run(args)
    imports=run(['nm','-D','--undefined-only',str(sh)]);exports=run(['nm','-D','--defined-only',str(sh)])
    ops={s.split()[-1] for s in imports.splitlines() if s.split()[-1].startswith('mj')}
    safe={'mj_version','mj_loadXML','mj_makeData','mj_deleteData','mj_deleteModel','mj_stateSize','mj_setState','mj_getState','mj_forward'}
    assert not {v for v in ops if not v.startswith('mjcb_')}-safe
    assert {v for v in ops if not v.startswith('mjcb_')}==safe
    libexpected='78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
    assert sha(LIB)==libexpected
    # Recreate the frozen FCL mesh byte stream from parent code without calling its script entry.
    cm=src(C,'geometry_binding/common.py');sys.path.insert(0,str(cm.parent))
    import common as not_geometry
    import importlib.util
    sp=importlib.util.spec_from_file_location('frozen_geometry',cm);g=importlib.util.module_from_spec(sp);sp.loader.exec_module(g)
    g.native_input(N/'shapes.bin')
    pack=N/'initial.bin';x=np.load(src(E,'bench_single_axis/new_initial_108.npy'),allow_pickle=False)
    assert x.shape==(108,) and x.dtype==np.float64;pack.write_bytes(x.tobytes())
    symbols_header={str(p.relative_to(MJ)):sha(p) for p in sorted((MJ/'include/mujoco').glob('*.h'))}
    fcl=src(P,'geometry/fcl_bench_static')
    ld=run(['ldd',str(fcl)])
    libs={}
    for line in (run(['ldd',str(sh)])+'\n'+ld).splitlines():
        parts=line.split()
        if '=>' in parts and len(parts)>2 and parts[2].startswith('/'):
            p=Path(parts[2]).resolve();libs[str(p)]=sha(p)
    store(N/'build_receipt.json',dict(compiler=str(exe),compiler_sha256=sha(exe),compiler_version=run([str(exe),'--version']).splitlines()[0],flags=flags,
        abi_floating='IEEE binary64; nearest-even; SSE FTZ/DAZ off checked at restored C API entry',library=str(LIB),library_sha256=sha(LIB),headers=symbols_header,
        linked_libraries=libs,object_sha256=sha(sh),source_sha256=sha(N/'readonly.cpp'),native_undefined_symbols=sorted(ops),defined_symbols=exports.splitlines(),
        fcl_binary_sha256=sha(fcl),fcl_source_sha256=sha(src(P,'geometry/fcl_static.cpp')),shapes_sha256=sha(N/'shapes.bin'),
        state_raw_sha256=sha(pack),compile_command=args,runtime_version='3.2.3',motion_entry_points=0))
    print('compiled and verified',sha(sh),len(ops))
if __name__=='__main__':main()
