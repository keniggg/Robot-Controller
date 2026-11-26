"""Compile the original static pair checker inside a new unsealed reproduction copy."""
import hashlib,json,os,shlex,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
target=root/'geometry/fcl_bench_static'
source=root/'geometry/fcl_static.cpp'
env=dict(os.environ,LD_LIBRARY_PATH='/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build(target):
    cflags=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','fcl'],text=True))
    cmd=['c++','-O2',str(source),'-o',str(target)]+cflags
    subprocess.run(cmd,check=True)
    return cmd
def inspect():
    lines=subprocess.check_output(['ldd',str(target)],env=env,text=True).splitlines()
    resolved={t:digest(Path(t).resolve()) for line in lines for t in line.split() if t.startswith('/') and Path(t).is_file()}
    return dict(checker_sha256=digest(source),executable_sha256=digest(target),resolved_libraries=resolved,
        compiler=subprocess.check_output(['c++','-dumpfullversion'],text=True).strip(),
        fcl_version=subprocess.check_output(['pkg-config','--modversion','fcl'],text=True).strip(),
        usage='direct static FCL only; no ROS master or node')
if __name__=='__main__':
    import sys
    if not target.exists():build(target)
    elif '--inspect-existing' not in sys.argv:raise FileExistsError('Use a new reproduction copy or --inspect-existing')
    receipt=inspect()
    if '--archive' in sys.argv:
        with (root/'audit/fcl_binary.json').open('x') as f:json.dump(receipt,f,indent=2)
    print(receipt['executable_sha256'],receipt['fcl_version'])
