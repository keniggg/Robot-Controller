"""06E offline bench audit. Read immutable predecessors and the sealed solver graph only."""
from functools import lru_cache
from pathlib import Path
import csv,hashlib,json,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1];VERS=ROOT.parent
A=VERS/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
C=VERS/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
D=VERS/'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c'
P=VERS/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
@lru_cache(None)
def index(root):
    return {p[2:] if p.startswith('./') else p:h for h,p in (r.split('  ',1) for r in (root/'SHA256SUMS').read_text().splitlines())}
@lru_cache(None)
def source(root,name):
    if digest(root/name)!=index(root)[name]:raise ValueError('frozen evidence mismatch: '+str(root/name))
    return root/name
def stamp(path,a):
    with (ROOT/path).open('x',encoding='utf8') as f:json.dump(a,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def csvtable(path,rows):
    with (ROOT/path).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def rows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def graph():
    with np.load(source(C,'interval_transition/finite_states.npz')) as x,np.load(source(C,'interval_transition/finite_enclosures.npz')) as e,np.load(source(C,'interval_transition/inflight_extra.npz')) as z,np.load(source(D,'nonlinear_invariance/extended_graph.npz')) as a:
        assert np.array_equal(z['destination'],a['states'][:,0,:]) and np.array_equal(z['source'],x['frozen'][:,-1,:])
        assert np.array_equal(x['normal'],x['frozen'][:,0,:])
        allstates=np.concatenate([x['frozen'],a['states']],axis=1)
        boxes=np.concatenate([e['frozen'],z['enclosures'][:,None],a['enclosures']],axis=1)
        assert allstates.shape==(247,448,24) and boxes.shape==(247,447,8,4)
        return x['normal'],x['references'],allstates,boxes,e['normal']
