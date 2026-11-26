"""Source registry. Parent bytes are authenticated before numerical use."""
import csv, hashlib, json
from functools import lru_cache
from pathlib import Path
R=Path(__file__).resolve().parents[1];V=R.parent
N={'D':'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c','C':'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589','B':'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921','A':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20','PREP':'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315','05':'SIM-VT-ROBUST-05_20261123T073404Z_744712'}
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for block in iter(lambda:f.read(2**20),b''):h.update(block)
 return h.hexdigest()
def get(p):return json.loads(Path(p).read_bytes())
def put(p,x):
 s=json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
 with (R/p).open('x',encoding='utf8') as f:f.write(s)
def tab(p,rs):
 with (R/p).open('x',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
def rows(p):
 with Path(p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
@lru_cache(None)
def manifest(k):return {f.removeprefix('./') if hasattr(f,'removeprefix') else (f[2:] if f.startswith('./') else f):h for h,f in (r.split('  ',1) for r in (V/N[k]/'SHA256SUMS').read_text().splitlines())}
def src(k,f):
 p=V/N[k]/f
 if sha(p)!=manifest(k)[f]:raise ValueError('source digest: '+str(p))
 return p
