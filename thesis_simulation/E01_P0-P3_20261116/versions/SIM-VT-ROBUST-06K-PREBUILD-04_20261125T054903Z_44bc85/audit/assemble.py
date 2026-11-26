"""Combine frozen, non-overlapping software receipts; does not start any tested component."""
import csv,hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def get(p): return json.loads((ROOT/p).read_bytes())
def sha(p): return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def save(p,d):
    (ROOT/p).write_text(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False)+"\n")
def table(p):
    with (ROOT/p).open(encoding="utf-8-sig",newline="") as f:return list(csv.DictReader(f))
def writecsv(p,rows):
    with (ROOT/p).open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def casefile(path,mod):
    supplied=Path(path)
    for p in [supplied,Path(mod)/supplied]:
        p=(ROOT/p).resolve()
        if p.is_file():return p.relative_to(ROOT).as_posix()
    raise FileNotFoundError(str(path))
def assemble():
    tests=[]
    for label,mod,jpath,source in [
        ("witness","off_guest_witness","off_guest_witness/tests.json",None),
        ("parent","integration","integration/tests.json",None),
        ("trust","trust_domains",None,"trust_domains/SIGNATURE_DOMAIN_TESTS.csv")]:
        if jpath:
            doc=get(jpath); rows=doc["cases"]+doc.get("additional",[])
        else: rows=table(source)
        for r in rows:
            key=str(r["id"])
            if label=="witness" and key.isdigit():key="W"+key.zfill(2)
            raw=casefile(r["raw"],mod)
            passed=r.get("pass",r.get("passed"))
            if passed not in [True,False,"True","False"]:raise ValueError((key,passed))
            tests.append(dict(id=label+"/"+key,group=label,name=r["name"],expected=r["expected"],
                observed=r["observed"],passed=passed in (True,"True"),raw=raw,sha256=sha(raw)))
    assert len(tests)>=30 and len({r['id'] for r in tests})==len(tests)
    save("fault_injection/QUALIFICATION_RESULTS.json",{"cases":tests,"total":len(tests),"passed":sum(t["passed"] for t in tests),
        "new_tests_only":True,"historical_43_rerun":False,"scope":"controlled software fixtures, no formal budget"})
    writecsv("fault_injection/QUALIFICATION_RESULTS.csv",tests)
if __name__=="__main__":assemble()
