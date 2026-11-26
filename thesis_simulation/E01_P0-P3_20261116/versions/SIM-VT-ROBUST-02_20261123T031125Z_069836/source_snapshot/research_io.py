from pathlib import Path
import csv,hashlib,json
D=Path(__file__).resolve().parents[1]
V=D.parent
R=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
T=V/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
O=V/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
def sha(p):
    digest=hashlib.sha256()
    with p.open('rb') as src:
        for chunk in iter(lambda:src.read(1048576),b''):digest.update(chunk)
    return digest.hexdigest()
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def table(p,header,data):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(data)
def identities():
    out=[]
    for r in rows(R/'raw/input_sha256.csv'):
        p=Path(r['path']);assert p.is_file() and sha(p)==r['sha256'],str(p)
        out.append([r['role'],str(p),r['sha256'],p.stat().st_size])
    with (R/'SHA256SUMS').open() as f:
        for line in f:
            h,n=line.rstrip().split('  ',1);p=R/n
            assert p.is_file() and sha(p)==h,str(p)
            out.append(['ROBUST-01 sealed',str(p),h,p.stat().st_size])
    for p in (R/'SHA256SUMS',):
        out.append(['archive index',str(p),sha(p),p.stat().st_size])
    table(D/'audit/parent_readback.csv',['role','path','sha256','bytes'],out)
    print(len(out),'read-only source entries verified')
if __name__=='__main__':identities()
