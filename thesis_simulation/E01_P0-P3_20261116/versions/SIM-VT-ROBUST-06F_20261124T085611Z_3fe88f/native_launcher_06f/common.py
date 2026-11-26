"""Unchanged parent artifacts are identified by SHA-256; all outputs are under this version."""
from pathlib import Path
import csv,hashlib,json,os,sys
from functools import lru_cache
ROOT=Path(__file__).resolve().parents[1]; N=ROOT/'native_launcher_06f'; W=ROOT/'watchdog'; S=ROOT/'single_axis_preflight'
V=ROOT.parent
P=V/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
A=V/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
C=V/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
E=V/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678'
MJ=V/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco'
LIB=MJ/'libmujoco.so.3.2.3'
def sha(p):
    v=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):v.update(b)
    return v.hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
@lru_cache(None)
def manifest(d):
    return {n.removeprefix('./') if hasattr(n,'removeprefix') else n[2:] if n.startswith('./') else n:h for h,n in (r.split('  ',1) for r in (d/'SHA256SUMS').read_text().splitlines())}
def src(d,n):
    p=d/n
    if sha(p)!=manifest(d)[n]:raise ValueError('source_hash:'+str(p))
    return p
def store(p,x):
    with p.open('x') as f:
        json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    fd=os.open(str(p.parent),os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)
def join_hash(values):return hashlib.sha256(json.dumps(values,sort_keys=True,separators=(',',':')).encode()).hexdigest()
def dump_csv(p,records):
    with p.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
def read_csv(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def env():
    old=os.environ
    return {**{k:old[k] for k in ('PATH','LANG','LC_ALL') if k in old},'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1','MUJOCO_GL':'disable','LD_LIBRARY_PATH':str(MJ)+':/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib'}
