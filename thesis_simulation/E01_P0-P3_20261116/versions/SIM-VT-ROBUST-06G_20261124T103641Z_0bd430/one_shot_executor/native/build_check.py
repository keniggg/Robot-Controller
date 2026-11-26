"""Compile the disabled backend and inspect its ELF. Never load a simulator or run an artifact."""
from pathlib import Path
import csv
import hashlib
import json
import os
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
V = ROOT.parent
F = V / 'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
PREP = V / 'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
ORIGINAL = F / 'native_launcher_06f'
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def doc(p):
    return json.loads(p.read_text())
def pinned(parent, rel):
    manifest = {line.split('  ',1)[1].removeprefix('./') if sys.version_info >= (3,9) else line.split('  ',1)[1].lstrip('./'): line.split('  ',1)[0]
                for line in (parent/'SHA256SUMS').read_text().splitlines()}
    p = parent/rel
    if digest(p)!=manifest[rel]:
        raise ValueError(str(p))
    return p
def checked_bytes(p,h):
    if digest(p) != h:
        raise ValueError('dependency drift: '+str(p))
def gen_pins():
    freeze = doc(ROOT/'source_inputs/freeze.json')
    f06ids = doc(pinned(F,'native_launcher_06f/identity_receipt.json'))['identities']
    if freeze['identities']!=f06ids:
        raise ValueError('06F frozen identity mismatch')
    build = doc(pinned(F,'native_launcher_06f/build_receipt.json'))
    scene = doc(pinned(PREP,'models/stop_bench/scene_contract.json'))
    model = pinned(PREP,'models/stop_bench/model.xml')
    roster = list(csv.DictReader(pinned(PREP,'geometry/pair_roster.csv').read_text().splitlines()))
    pairs = [(int(i['i']),int(i['j'])) for i in roster if i['relation']=='must_check']
    names={int(r[k]):r[v] for r in roster for k,v in [('i','a'),('j','b')]}
    source = pinned(F,'native_launcher_06f/initial.bin').read_bytes()
    reference = tuple(doc(pinned(F,'admission/future_edge_review.json'))['reference_8'])
    assert freeze['reference']==list(reference) and struct.unpack('<108d',source)[25:33]==reference
    assert [(r['i'],r['j']) for r in freeze['pairs']]==pairs and len(pairs)==85 and len(names)==17
    assert scene['model_sha256']==digest(model)==f06ids['model_hash']
    for name, sha in scene['asset_sha256'].items():
        checked_bytes(pinned(PREP,'models/stop_bench/assets/'+name),sha)
    shapes=pinned(F,'native_launcher_06f/shapes.bin')
    checked_bytes(shapes,build['shapes_sha256'])
    parts=['#pragma once','#include <array>','#include <utility>','namespace pins {','struct Pin {const char* name;const char* sha;};']
    add=lambda name, value:parts.append('inline constexpr char '+name+'[]='+json.dumps(str(value),ensure_ascii=False)+';')
    for k,val in {'bundle_root':ROOT,'model_path':model,'shape_path':shapes,'model_sha':digest(model),
                  'state_sha':f06ids['initial_state_hash'],'shape_hash':digest(shapes),'mujoco_sha':build['library_sha256'],
                  'libm_sha':freeze['float_env']['libm_hash']}.items():add(k,val)
    for lab,items in [('assets',scene['asset_sha256']),('identities',f06ids)]:
        parts.append('inline constexpr std::array<Pin,'+str(len(items))+'> '+lab+'={{'+','.join('{'+json.dumps(k)+','+json.dumps(x)+'}' for k,x in sorted(items.items()))+'}};')
    parts.append('inline constexpr std::array<std::pair<int,int>,85> pairs={{'+','.join('{%d,%d}'%p for p in pairs)+'}};')
    parts.append('inline constexpr std::array<const char*,17> geometry_names={{'+','.join(json.dumps(names[i]) for i in range(17))+'}};')
    parts.append('inline constexpr std::array<double,8> row0={{'+','.join(v.hex() for v in reference)+'}};')
    parts.append('inline constexpr std::array<double,85> pre_fcl_m={{'+','.join(r['distance_m'].hex() for r in freeze['pairs'])+'}};')
    parts.append('}')
    (HERE/'generated_pins.hpp').write_text('\n'.join(parts)+'\n')
    return build
def invoke(args,env=None):
    return subprocess.run([str(a) for a in args],check=True,capture_output=True,text=True,env=env).stdout
def main():
    build=gen_pins()
    for dep,h in build['linked_libraries'].items():checked_bytes(Path(dep),h)
    mj=Path(build['library']);cc=Path(build['compiler'])
    checked_bytes(cc,build['compiler_sha256'])
    for header,h in build['headers'].items():checked_bytes(mj.parent/header,h)
    flags=['-std=c++17','-O2','-g0','-fPIC','-fvisibility=hidden','-fvisibility-inlines-hidden','-fno-fast-math',
           '-ffp-contract=off','-frounding-math','-Wno-ignored-attributes','-I'+str(mj.parent/'include'),
           '-I/opt/ros/noetic/include','-I/usr/include/eigen3','-I'+str(HERE)]
    compiler_commands=[]
    for stem in ['native','geometry','receipt']:
        a=[str(cc),*flags,'-c',str(HERE/(stem+'.cpp')),'-o',str(HERE/(stem+'.o'))]
        compiler_commands.append(a);invoke(a)
    # Linker version script makes even library-generated C++ template symbols local.
    lib=HERE/'native_zero.so'
    route=str(mj.parent)+':/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib'
    a=[str(cc),'-shared','-Wl,-z,defs,-z,relro,-z,now', '-Wl,--version-script='+str(HERE/'exports.map'),
       '-Wl,-rpath,'+route,*(str(HERE/(m+'.o')) for m in ['native','geometry','receipt']),
       str(mj),'/opt/ros/noetic/lib/x86_64-linux-gnu/libfcl.so','-lcrypto','-ljson-c','-ldl','-o',str(lib)]
    compiler_commands.append(a);invoke(a)
    imp=invoke(['nm','-D','--undefined-only',lib]);exports=invoke(['nm','-D','--defined-only',lib])
    imports=sorted({ln.split()[-1] for ln in imp.splitlines() if ln.split()[-1].startswith('mj')})
    assert not ({'mj_step','mj_step1','mj_step2','mj_forward','mj_Euler','mj_RungeKutta','mj_copyData'}&set(imports))
    assert {'mj_kinematics','mj_setState','mj_getState','mj_makeData'}<=set(imports)
    assert sorted(s.split()[-1] for s in exports.splitlines())==['ng_close','ng_commit','ng_diagnostics','ng_distances','ng_environment','ng_error','ng_read','ng_restore','ng_status','ng_stop']
    # Force strict typechecking of the proposed future branch without linking or running a nonzero-budget binary.
    text=(HERE/'release.hpp').read_text();assert text.count('native_budget=0;')==1
    import tempfile
    with tempfile.TemporaryDirectory(dir=HERE) as td:
        temp=Path(td)
        (temp/'release.hpp').write_text(text.replace('native_budget=0;','native_budget=1;'))
        for name in ['native.cpp','receipt.cpp']:
            (temp/name).write_bytes((HERE/name).read_bytes())
            invoke([str(cc),*flags,'-fsyntax-only',str(temp/name)])
    engine = pinned(F,'audit/originals/SIM-VT-ROBUST-06B_20261124T045009Z_1f3921/native_discrete_model/upstream_3.2.3/src/engine/engine_core_smooth.c')
    assert 'd->geom_xpos+3*i, d->geom_xmat+9*i' in engine.read_text()
    ldd=invoke(['ldd',lib],env={**os.environ,'LD_LIBRARY_PATH':route})
    dependencies={str(Path(line.split()[2]).resolve()):digest(Path(line.split()[2]))
                  for line in ldd.splitlines() if len(line.split())>2 and line.split()[1]=='=>' and line.split()[2].startswith('/')}
    assert all(dependencies.get(dep)==h for dep,h in build['linked_libraries'].items())
    files=['edge_lock.hpp','common.hpp','geometry.cpp','receipt.cpp','native.cpp','release.hpp','receipt.hpp','generated_pins.hpp','exports.map',
           'build_check.py','backend.py','native_zero.so']
    report=dict(status='DEFAULT_ZERO_NATIVE_BACKEND_COMPILED',integrations=0,mj_step_invocations=0,
       test_native_state_restores=0,test_native_distance_queries=0,synthetic_only_this_round=True,
       compiler_commands=compiler_commands,compiler_sha256=digest(cc),artifacts={n:digest(HERE/n) for n in files},headers=build['headers'],
       native_imports=imports,exported_symbols=exports.splitlines(),runtime_dependencies=dependencies,
       engine_kinematics_source=str(engine),engine_source_sha256=digest(engine),fcl_original=str(pinned(PREP,'geometry/fcl_static.cpp')),
       fcl_original_sha256=build['fcl_source_sha256'],prospective_branch='both translation units syntax-checked with budget=1, zero signer, no object emitted',
       raw_call_site_count=(HERE/'native.cpp').read_text().count('mj_step('),future_numeric_runtime_unvalidated=True)
    (HERE/'build_receipt.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    print(report['status'], len(imports),'MJ imports; real calls = 0')
if __name__=='__main__':main()
