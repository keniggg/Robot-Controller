"""Read frozen primary inputs and create artifacts only in this research version."""
from pathlib import Path
from functools import lru_cache
import csv, hashlib, json
ROOT=Path(__file__).resolve().parents[1]
V=ROOT.parent
names={'C':'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589','B':'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921','A':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20','PREP':'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315','05':'SIM-VT-ROBUST-05_20261123T073404Z_744712','04A':'SIM-VT-ROBUST-04A_20261123T070016Z_173aff','02':'SIM-VT-ROBUST-02_20261123T031125Z_069836','REGION':'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561','ONLINE':'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9','INDEP':'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526','REAPPEAR':'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877','COOBS':'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'}
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
@lru_cache(None)
def listing(k):
    rows={}
    for line in (V/names[k]/'SHA256SUMS').read_text().splitlines():
        h,f=line.split('  ',1)
        if f.startswith('./'):f=f[2:]
        assert len(h)==64 and f not in rows and not Path(f).is_absolute() and '..' not in Path(f).parts
        rows[f]=h
    return rows
def verified(k,f):
    p=V/names[k]/f
    if sha(p)!=listing(k)[f]:raise ValueError(str(p))
    return p
def get(p):return json.loads(Path(p).read_bytes())
def rows(p):
    with Path(p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def put(p,data):
    with (ROOT/p).open('x',encoding='utf-8') as f:json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def table(p,data):
    with (ROOT/p).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
