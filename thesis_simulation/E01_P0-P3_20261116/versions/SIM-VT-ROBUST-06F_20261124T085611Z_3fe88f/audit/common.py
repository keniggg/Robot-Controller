"""Authenticated paths and exclusive outputs for the isolated 06F research version."""
import csv
import hashlib
import json
from functools import lru_cache
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
VERS=ROOT.parent
PARENTS={k:VERS/v for k,v in {
    'E':'SIM-VT-ROBUST-06E_20261124T065303Z_32d678','D':'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c',
    'C':'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589','B':'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921',
    'A':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'}.items()}
def digest(file):
    h=hashlib.sha256()
    with Path(file).open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()
def get(p):
    return json.loads(Path(p).read_bytes())
def rows(p):
    with Path(p).open('r',encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def put(rel,data):
    with (ROOT/rel).open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def table(rel,data):
    with (ROOT/rel).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
@lru_cache(None)
def entries(key):
    return {p.lstrip('./'):h for h,p in (s.split('  ',1) for s in (PARENTS[key]/'SHA256SUMS').read_text().splitlines())}
@lru_cache(None)
def source(key,rel):
    p=PARENTS[key]/rel
    if digest(p)!=entries(key)[rel]:
        raise ValueError('Frozen source digest mismatch: '+str(p))
    return p
