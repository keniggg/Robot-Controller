"""Compile the observer only. No model is opened or constructed here."""
import hashlib,json,subprocess,shlex
from pathlib import Path
R=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
cfg=json.loads((R/'basis/build_receipt.json').read_bytes());lib=Path(cfg['library']);sdk=lib.parent
assert sha(lib)==cfg['library_sha256'];assert all(sha(sdk/n)==h for n,h in cfg['headers'].items())
flags=['-O2','-fno-fast-math','-ffp-contract=off','-frounding-math','-I'+str(sdk/'include')]
objs=R/'model_fields.o';exe=R/'static_probe'
calls=[['/usr/bin/gcc',*flags,'-c',str(R/'basis/model_fields.c'),'-o',str(objs)],
    ['/usr/bin/g++','-std=c++17',*flags,'-I/opt/ros/noetic/include','-I/usr/include/eigen3',str(R/'static_probe.cpp'),str(objs),str(lib),'-L/opt/ros/noetic/lib','-L/opt/ros/noetic/lib/x86_64-linux-gnu','-Wl,--disable-new-dtags','-lfcl','-lccd','-loctomap','-loctomath','-ljson-c','-ljsoncpp','-lm','-ldl','-Wl,-rpath,'+str(sdk)+':/opt/ros/noetic/lib:/opt/ros/noetic/lib/x86_64-linux-gnu', '-Wl,-z,now','-o',str(exe)]]
for c in calls:subprocess.run(c,check=True)
undefined=subprocess.check_output(['nm','-D','--undefined-only',str(exe)],text=True).splitlines()
functions=sorted(set(s.split()[-1] for s in undefined if s.split()[-1].startswith('mj')))
assert not any('XML' in f or 'step' in f or 'compile' in f for f in functions)
ldd=subprocess.check_output(['ldd',str(exe)],text=True);deps={}
for line in ldd.splitlines():
 name=line.split('=>',1)[-1].strip().split(' ',1)[0]
 if name.startswith('/'):deps[str(Path(name).resolve())]=sha(name)
assert cfg['library_sha256'] in deps.values() and any('libfcl' in n and h==cfg['linked_libraries'].get(n) for n,h in deps.items())
doc=dict(exe=sha(exe),compiler=sha('/usr/bin/g++'),commands=calls,undefined_mujoco=functions,fcl_symbols=[s.split()[-1] for s in undefined if ('_ZN3fcl7collideI' in s or '_ZN3fcl8distanceI' in s)],linked_dependencies=deps,source=sha(R/'static_probe.cpp'),observation_core=sha(R/'basis/same_state.cpp'))
assert len(doc['fcl_symbols'])==2
(R/'static_probe_identity.json').write_text(json.dumps(doc,indent=2)+'\n')
