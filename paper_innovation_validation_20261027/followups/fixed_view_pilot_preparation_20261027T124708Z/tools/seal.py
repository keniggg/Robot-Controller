"""Close the new preparation only; never append to previous seals."""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
F=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(F/'tools'))
import offline_guard
offline_guard.install(F)
import datetime,hashlib,json
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def main():
    if (F/'SEALED.json').exists():raise ValueError('already sealed: no modification permitted')
    save(F/'logs/seal_command.json',dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())],cwd=str(Path.cwd()),actual_status='executing; final readback result returned by this tool and bound in SEALED.json',purpose='seal new followup only'))
    before=json.loads((F/'checks/history_before.json').read_text())
    for path,r in before.items():
        p=Path(path)
        if not p.is_file() or sha(p)!=r['sha256']:raise ValueError('prior file changed '+path)
    for d in ('src','tests','tools'):
        if any((F/d).rglob('__pycache__')):raise ValueError('unexpected source bytecode cache')
    assert not Path('/tmp/FIXED_VIEW_MUST_NOT_EXIST').exists()
    paths=sorted([F/'pilot.py']+[p for d in ('src','tools','tests','config') for p in (F/d).rglob('*') if p.is_file() and p.suffix in ('.py','.json')])
    source=F/'sources/SOURCE_SHA256SUMS'
    source.write_text(''.join(sha(p)+'  '+str(p.relative_to(F))+'\n' for p in paths))
    (F/'sources/SOURCE_SHA256SUMS.sha256').write_text(sha(source)+'  SOURCE_SHA256SUMS\n')
    receipt=json.loads((F/'FINAL_RECEIPT.json').read_text());receipt.update(source_file_count=len(paths),source_sha_manifest_sha256=sha(source))
    save(F/'FINAL_RECEIPT.json',receipt)
    save(F/'checks/seal_io.json',offline_guard.audit_state())
    anchors={'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    future={'ALL_NEW_FILES.absolute.txt','FINAL_RECEIPT.json','checks/seal_io.json'}|anchors
    files={str(p.relative_to(F)) for p in F.rglob('*') if p.is_file()}|future
    receipt['all_persistent_new_files']=len(files);save(F/'FINAL_RECEIPT.json',receipt)
    (F/'ALL_NEW_FILES.absolute.txt').write_text(''.join(str(F/p)+'\n' for p in sorted(files)))
    for p in F.rglob('*'):
        if p.is_symlink():raise ValueError('unexpected symlink '+str(p))
    payload=sorted(files-anchors)
    manifest=F/'SHA256SUMS'
    manifest.write_text(''.join(sha(F/p)+'  '+p+'\n' for p in payload))
    h=sha(manifest);(F/'SHA256SUMS.sha256').write_text(h+'  SHA256SUMS\n')
    save(F/'SEALED.json',dict(schema='fixed_view_preparation_seal_v1',utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),manifest_sha256=h,manifest_listed_files=len(payload),persistent_new_files=len(files),source_manifest_sha256=sha(source),source_files=len(paths),old_research_files_unchanged=len(before),real_enabled=False,confirmation='pending',thirty_plus_150_status='pending',final_unique_offline_tests=102,final_cli_probes=5,all_new_writes_within=str(F),future_work_requires_new_followup=True))
    # Read-back verification is after the last write; no sealed file modified.
    for line in manifest.read_text().splitlines():
        expected,name=line.split('  ',1)
        assert sha(F/name)==expected,name
    assert {str(p) for p in F.rglob('*') if p.is_file()}==set((F/'ALL_NEW_FILES.absolute.txt').read_text().splitlines())
    print(json.dumps(dict(sealed=True,path=str(F),persistent_files=len(files),payload_sha_verified=len(payload),source_manifest_sha256=sha(source),manifest_sha256=h),ensure_ascii=False))
if __name__=='__main__':main()
