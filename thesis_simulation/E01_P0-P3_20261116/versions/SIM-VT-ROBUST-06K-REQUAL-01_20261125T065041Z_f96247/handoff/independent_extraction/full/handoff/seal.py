"""Create and verify the two REQUAL-01 handoffs after all contributing producers have closed."""
import argparse
import hashlib
import json
import os
import shutil
import stat
import subprocess
import sys
import time
import zipfile
from pathlib import Path, PurePosixPath

H=Path(__file__).resolve().parent
ROOT=H.parent
LABEL='20261125T065041Z_f96247'
FULL=H/('ROBUST_06K_REQUAL_01_WINDOWS_FULL_'+LABEL+'.zip')
CHAT=H/('ROBUST_06K_REQUAL_01_CHAT_REVIEW_'+LABEL+'.zip')
DEST=H/'independent_extraction'
MJB='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
MATERIAL={'handoff/seal.py','handoff/verify_extracted.py','handoff/README.md'}
MAX_CHAT=5000000
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for buf in iter(lambda:f.read(1024*1024),b''):h.update(buf)
    return h.hexdigest()
def read(p):return json.loads(p.read_bytes())
def put(p,v):
    with p.open('x') as f:
        json.dump(v,f,indent=2,ensure_ascii=False);f.write('\n');f.flush();os.fsync(f.fileno())
def require(test,msg):
    if not test:raise RuntimeError(msg)
def files_at(root):
    files={}
    for p in sorted(root.rglob('*')):
        require(not p.is_symlink(),'symlink not allowed '+str(p))
        if p.is_file():
            rel=p.relative_to(root).as_posix()
            require('\n' not in rel and '\r' not in rel and '\\' not in rel,'ambiguous name')
            files[rel]=p
    return files
def source_members():
    files={}
    for p in sorted(ROOT.iterdir()):
        if p==H:continue
        require(not p.is_symlink(),'source link')
        if p.is_dir():
            for relative,f in files_at(p).items():files[p.name+'/'+relative]=f
        elif p.is_file():files[p.name]=p
    for n in MATERIAL:files[n]=ROOT/n
    require('SHA256SUMS' in files and 'validators/readback.py' in files,'unsigned source inventory or unfinished native reader')
    require(any(k.startswith('reports/') and k.endswith('.md') for k in files),'technical reports missing')
    require(any(k.startswith('figures/') and k.endswith('.png') for k in files),'technical figures missing')
    require('certificates/qualification_matrix.json' in files,'certificate qualification results incomplete')
    require(not any('__pycache__' in PurePosixPath(k).parts for k in files),'unrequested cache in source')
    return files
def parse_manifest(raw):
    entries={}
    for s in raw.decode('utf8').splitlines():
        h,sep,k=s.partition('  ')
        require(sep and len(h)==64 and all(c in '0123456789abcdef' for c in h) and k not in entries,'invalid manifest line '+s)
        entries[k]=h
    return entries
def pack(path,members):
    require('PACKAGE_SHA256SUMS' not in members,'reserved manifest name')
    manifest={n:sha(p) for n,p in sorted(members.items())}
    index=''.join(h+'  '+n+'\n' for n,h in manifest.items()).encode()
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6,allowZip64=True) as z:
        for n,p in sorted(members.items()):z.write(p,n)
        z.writestr('PACKAGE_SHA256SUMS',index)
    with path.open('rb') as f:os.fsync(f.fileno())
    return manifest
def unpack(path,where,truth):
    require(not where.exists(),'extraction tree must be new '+str(where))
    where.mkdir(parents=True)
    with zipfile.ZipFile(path) as z:
        names=z.namelist();require(len(set(names))==len(names),'ZIP duplicate')
        require(set(names)==set(truth)|{'PACKAGE_SHA256SUMS'},'ZIP member roster')
        for item in z.infolist():
            n=item.filename; safe=PurePosixPath(n)
            require(not safe.is_absolute() and '..' not in safe.parts and '\\' not in n and ':' not in n,'unsafe ZIP path')
            require(not item.is_dir() and not stat.S_ISLNK(item.external_attr>>16),'unexpected member type')
            f=where.joinpath(*safe.parts);f.parent.mkdir(parents=True,exist_ok=True)
            with z.open(item) as src,f.open('xb') as dst:shutil.copyfileobj(src,dst,1024*1024)
            f.chmod(0o555 if (item.external_attr>>16)&0o111 else 0o444)
    declared=parse_manifest((where/'PACKAGE_SHA256SUMS').read_bytes());require(declared==truth,'independent ZIP manifest changed')
    rows={n:sha(where/n) for n in sorted(declared)};require(rows==declared,'extracted SHA mismatch')
    return {'archive':path.name,'compressed_bytes':path.stat().st_size,'sha256':sha(path),'payload_files':len(rows),'zip_members':len(rows)+1,
            'payload_bytes':sum((where/n).stat().st_size for n in rows),'member_manifest_sha256':sha(where/'PACKAGE_SHA256SUMS'),'all_files_sha256':True,'crc_checked_on_full_stream_read':True,'fresh_empty_destination':str(where)}
def choose_chat(full):
    selected={}
    for n,p in full.items():
        s=PurePosixPath(n);parts=s.parts
        if s.suffix.lower() not in {'.json','.csv','.md','.log','.txt','.py','.png'} and s.name!='SHA256SUMS':continue
        summary=(parts[0] in ['reports','audit','results'] or n in MATERIAL or n in {'SHA256SUMS','model/identity.json','sources/IDENTITY.json','sources/CONSUMED.csv','build/closed_audit.json','build/P1_P2_隔离构建与计数说明.md',
            'build/isolation_once_spent.json','build/latest_probe_pass.json','validators/recheck.py','validators/readback.py','validators/static_trace.py','validators/static_probe_identity.json',
            'certificates/operator_identity.json','certificates/qualification_matrix.json','certificates/prepared_gate_results.json','certificates/finite/numeric_receipt.json',
            'certificates/terminal/numeric_receipt.json','certificates/geometry/local_geometry.json','certificates/logical_sources.json','checks/control_record/receipt.json'})
        if n.startswith('build/compile_') and s.name in {'receipt.json','worker.log','outer.json'}:summary=True
        if n.startswith('checks/static_') and s.name=='results.json':summary=True
        if n.startswith('checks/geometry_reader/') and s.name in {'topology_diagnostic.json','change.diff','mesh_change.diff'}:summary=True
        if n=='certificates/certificate_requalification_matrix.csv':summary=True
        if n.startswith('qualification/') and s.name in {'STATIC_QUALIFICATION.json','native_runtime.json','runtime_hashes.json'}:summary=True
        if n.startswith('qualification/') and s.suffix=='.md':summary=True
        if n.startswith('qualification/') and s.name in {'call_counts.json','fcl_native.csv','state.json','summary.json','fcl.json','structure.json','runtime.json','readback.json'}:summary=True
        if any('attempt' in x.lower() or 'failure' in x.lower() for x in parts):summary=True
        if n.startswith('figures/') and s.suffix=='.png':summary=True
        if summary:selected[n]=p
    selected['handoff/FULL_EXTRACTION_RECEIPT.json']=H/'FULL_EXTRACTION_RECEIPT.json'
    selected['handoff/EXTRACTED_COVERAGE.json']=DEST/'semantic_reconciliation.json'
    return selected
def native(full):
    out=DEST/'recheck';command=[sys.executable,'-B',str(full/'validators/recheck.py'),'--sha256',MJB,'--out',str(out)]
    env=os.environ.copy();env['PYTHONDONTWRITEBYTECODE']='1';env['OPENBLAS_NUM_THREADS']='1'
    start=time.monotonic_ns()
    with (DEST/'independent_recheck.log').open('xb') as f:
        r=subprocess.run(command,cwd=full,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=180)
    outer={'argv':command,'returncode':r.returncode,'elapsed_ms':(time.monotonic_ns()-start)/1e6,'cwd':str(full),'post_compilation_MJB_only':True}
    put(DEST/'independent_recheck_process.json',outer)
    require(r.returncode==0,'independent MJB-only check failed; preserve '+str(out))
    verifier=[sys.executable,'-B',str(full/'handoff/verify_extracted.py'),str(full),str(out),str(DEST/'semantic_reconciliation.json')]
    subprocess.run(verifier,cwd=full,env=env,check=True,timeout=120)
    return outer,read(DEST/'semantic_reconciliation.json')
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--sealed-source',action='store_true',required=True);parser.parse_args()
    members=source_members()
    require(not DEST.exists() and not FULL.exists() and not CHAT.exists(),'existing evidence must be retained')
    frozen=parse_manifest(members['SHA256SUMS'].read_bytes())
    # The root index can use its own stated handoff exclusion; all package payloads additionally have a closed ZIP index.
    for n,h in frozen.items():require(n in members and sha(members[n])==h,'root source hash '+n)
    fulltruth=pack(FULL,members);fr=unpack(FULL,DEST/'full',fulltruth)
    outer,evidence=native(DEST/'full')
    for n,h in fulltruth.items():require(sha(DEST/'full'/n)==h and sha(members[n])==h,'payload changed during readback '+n)
    put(H/'FULL_EXTRACTION_RECEIPT.json',dict(verification='PASS',archive=fr,root_source_sha256_entries=len(frozen),native=outer,observed=evidence))
    small=choose_chat(members);truth=pack(CHAT,small);require(CHAT.stat().st_size<=MAX_CHAT,'CHAT exceeds requested size')
    cr=unpack(CHAT,DEST/'chat',truth)
    detached={'status':'PASS','full':fr,'chat':cr,'fresh_native_recheck':evidence,
        'full_external_receipt_sha256':sha(H/'FULL_EXTRACTION_RECEIPT.json'),'review_cap_bytes':MAX_CHAT,'unchanged_after_native_reload':True,'working_directories':str(DEST),
        'package_hash_design':'each ZIP covers its members except its own internal hash list; hashes of whole ZIPs plus independently extracted native and math receipts are detached. The chat ZIP contains the full archive receipt.'}
    put(H/'INDEPENDENT_EXTRACTION_RECEIPT.json',detached)
    with (H/'ZIP_SHA256SUMS').open('x') as f:
        for path in (FULL,CHAT,H/'FULL_EXTRACTION_RECEIPT.json',H/'INDEPENDENT_EXTRACTION_RECEIPT.json',DEST/'semantic_reconciliation.json',DEST/'independent_recheck_process.json'):
            f.write(sha(path)+'  '+path.relative_to(H).as_posix()+'\n')
    print(json.dumps({'windows':fr,'chat':cr},ensure_ascii=False))
if __name__=='__main__':main()
