from pathlib import Path
from functools import lru_cache
import csv, hashlib, json
ROOT=Path(__file__).resolve().parents[1]
V=ROOT.parent
C=V/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
PREP=V/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
HAND=V/'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def read(p):return json.loads(Path(p).read_bytes())
def csvrows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def dump(p,obj):
    with (ROOT/p).open('x',encoding='utf8') as f: json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def table(p,rows):
    with (ROOT/p).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
@lru_cache(None)
def manifest(root):
    return {(path[2:] if path.startswith('./') else path):h for h,path in (s.split('  ',1) for s in (root/'SHA256SUMS').read_text().splitlines())}
@lru_cache(None)
def sealed(root,rel):
    p=root/rel
    if sha(p)!=manifest(root)[rel]:raise ValueError('source sha256: '+str(p))
    return p
