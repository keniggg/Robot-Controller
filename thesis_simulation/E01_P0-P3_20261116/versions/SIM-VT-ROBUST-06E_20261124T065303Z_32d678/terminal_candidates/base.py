from pathlib import Path
import csv,hashlib,json
T=Path(__file__).resolve().parent
E=T.parent
D=E.parent/'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c'
C=E.parent/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
def get(p): return json.loads(p.read_bytes())
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
 return h.hexdigest()
def save(p,v):
 with p.open('x',encoding='utf8') as f:json.dump(v,f,indent=2,ensure_ascii=False,allow_nan=False)
def readrows(p):
 with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def table(p,rs):
 with p.open('x',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
def sealed(parent,rel):
 lines=(parent/'SHA256SUMS').read_text().splitlines();ms={k.lstrip('./'):h for h,k in (x.split('  ',1) for x in lines)}
 assert sha(parent/rel)==ms[rel],rel
 return parent/rel
