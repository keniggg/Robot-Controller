"""Version-specific immutable inputs and small UTF-8 study outputs."""
import csv
import hashlib
import json
from pathlib import Path
from functools import lru_cache

ROOT = Path(__file__).resolve().parents[1]
VERS = ROOT.parent
NAMES = {
    "06B":"SIM-VT-ROBUST-06B_20261124T045009Z_1f3921","06A":"SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20",
    "PREP":"SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315","05":"SIM-VT-ROBUST-05_20261123T073404Z_744712",
    "04A":"SIM-VT-ROBUST-04A_20261123T070016Z_173aff","02":"SIM-VT-ROBUST-02_20261123T031125Z_069836",
    "DIAG":"SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910","REGION":"SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561",
    "ONLINE":"SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9","INDEP":"SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526",
    "REAPPEAR":"SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877",
}

def sha(path):
    digest=hashlib.sha256()
    with Path(path).open("rb") as stream:
        for part in iter(lambda:stream.read(1048576),b""):
            digest.update(part)
    return digest.hexdigest()

@lru_cache(maxsize=None)
def index(key):
    entries={}
    for line in (VERS/NAMES[key]/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        h, name = line.split("  ",1)
        if name.startswith("./"): name=name[2:]
        assert name not in entries and len(h)==64
        entries[name]=h
    return entries

def verified(key,name):
    path=VERS/NAMES[key]/name
    assert sha(path)==index(key)[name],path
    return path

def get(path):
    return json.loads(Path(path).read_bytes())

def dump(name,obj):
    with (ROOT/name).open("x",encoding="utf-8") as f:
        json.dump(obj,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")

def csv_write(name,rows):
    with (ROOT/name).open("x",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def records(path):
    with Path(path).open(encoding="utf-8-sig",newline="") as f: return list(csv.DictReader(f))
