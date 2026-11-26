"""Read sealed predecessor files; path lookup always uses the full version identity."""
from pathlib import Path
import csv
import hashlib
import json

ROOT=Path(__file__).resolve().parents[1]
VERS=ROOT.parent
V={
 'a':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20',
 'prep':'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315',
 '05':'SIM-VT-ROBUST-05_20261123T073404Z_744712',
 '04a':'SIM-VT-ROBUST-04A_20261123T070016Z_173aff',
 '03a':'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04',
 '02':'SIM-VT-ROBUST-02_20261123T031125Z_069836',
 'online':'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9',
 'indep':'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526',
 'reappear':'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'}
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
 return h.hexdigest()
def indices(key):
 root=VERS/V[key]
 return dict((name,h) for h,name in (line.split('  ',1) for line in (root/'SHA256SUMS').read_text().splitlines()))
def verified(key,name):
 root=VERS/V[key]; p=root/name
 assert sha(p)==indices(key)[name],p
 return p
def j(p):return json.loads(Path(p).read_bytes())
def save(name,obj):
 with (ROOT/name).open('x',encoding='utf-8') as f:json.dump(obj,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def write_rows(name,rows):
 with (ROOT/name).open('x',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
