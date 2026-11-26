from pathlib import Path
import csv, json, hashlib
D=Path(__file__).resolve().parents[1]
C=D.parent/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
T=D/'terminal_sets'
N=D/'nonlinear_invariance'
def read(p): return json.loads(p.read_bytes())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(p,obj):
    with p.open('x',encoding='utf8') as f: json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False)
def csvout(p,rs):
    with p.open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
def rows(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
