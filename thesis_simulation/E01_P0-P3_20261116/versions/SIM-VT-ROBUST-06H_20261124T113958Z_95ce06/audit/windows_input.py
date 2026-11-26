"""Read the uploaded Windows audit as evidence. Never import or execute ZIP content."""
import csv
import io
import shutil
import zipfile
from pathlib import Path
from p0 import ROOT,G,sha,put,check
from portable_verify import portable_name
import hashlib
import json
def digest(b):return hashlib.sha256(b).hexdigest()
def main():
    name='ROBUST_06G_CHAT_REVIEW_20261124T111419Z.zip'
    src=ROOT.parents[2]/name
    check(sha(src)=='a8fe917bdf8de1e6f811619035b54d6b8229b3395b1ff88c612d7f73707799eb','Windows input identity')
    dest=ROOT/'inputs'/name
    shutil.copyfile(src,dest);check(sha(src)==sha(dest),'copy')
    with zipfile.ZipFile(dest) as z:
        names=z.namelist()
        check(len({portable_name(n) for n in names})==len(names) and z.testzip() is None,'CRC/path')
        checks={};hashes={n:digest(z.read(n)) for n in names}
        for manifest in ['PACKAGE_SHA256SUMS','SHA256SUMS']:
            pairs=[line.split('  ',1) for line in z.read(manifest).decode('utf-8-sig').splitlines()]
            check(len(pairs)==len({n for h,n in pairs}) and all(h==hashes[n] for h,n in pairs),'digest '+manifest)
            checks[manifest]=len(pairs)
            if manifest=='PACKAGE_SHA256SUMS':check(set(names)-{manifest}=={n for _,n in pairs},'outer exhaustive')
        rows=[]
        for n in names:
            r=n[len('evidence/'):] if n.startswith('evidence/') else None
            local=G/r if r else None
            if r and local.is_file():check(hashes[n]==sha(local),'parent differs '+r)
            rows.append([n,len(z.read(n)),hashes[n],r or '', 'MATCH' if r and local.is_file() else ('ABSENT' if r else 'WINDOWS_AUDIT')])
        with (ROOT/'audit/windows_input_members.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f);w.writerow(['member','bytes','sha256','ubuntu_parent_path','comparison']);w.writerows(rows)
        tech=json.loads(z.read('technical_verification.json'))
        ready=z.read('first_step_readiness.md').decode('utf-8-sig')
        check(tech['release']=={'NATIVE_BUDGET':0,'NATIVE_PUBLIC_KEY':None,'NATIVE_TRIAL':None} and 'APPLICATION_READY_ONLY' in ready,'Windows scope')
        keys=[n for n in names if 'public' in n.lower() or n.lower().endswith(('.pem','.pub'))]
        check(len(keys)==1 and keys[0].endswith('/test_authority_public.hex'),'key classification')
        put(ROOT/'audit/windows_input_receipt.json',dict(archive=name,sha256=sha(dest),bytes=dest.stat().st_size,
             entries=len(names),checked=checks,same_as_06G=sum(r[-1]=='MATCH' for r in rows),new_windows_records=sum(r[-1]=='WINDOWS_AUDIT' for r in rows),
             omitted_parent_files=[r[0] for r in rows if r[-1]=='ABSENT'],release_06G=tech['release'],key_files=keys,
             no_production_authority_supplied=True,reported='APPLICATION_READY_ONLY',native_execution='BLOCKED',archive_code_executed=False))
if __name__=='__main__':main()
