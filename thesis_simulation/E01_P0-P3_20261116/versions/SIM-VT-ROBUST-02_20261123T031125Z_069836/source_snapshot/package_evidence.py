"""Build two standalone archives, reopen and extract each to fresh space on the study SSD."""
import os,shutil,tempfile,zipfile
from research_io import *
from make_windows_handoff import member, name_key, file_digest, list_bytes, LIST_NAME, verify
O=D/'handoff'
def gather():
    all_files={}
    for directory,dirs,names in os.walk(D,followlinks=False):
        base=Path(directory)
        dirs[:]=[n for n in dirs if n not in {'handoff','cache','mpl_cache','__pycache__','pycache','.cache'} and not (base/n).is_symlink()]
        for n in names:
            p=base/n
            if p.is_symlink() or not p.is_file() or p.suffix in ('.pyc','.pyo') or n=='SHA256SUMS': continue
            rel=p.relative_to(D).as_posix();name_key(rel);all_files[rel]=p
    return all_files
def build(stage,tag,paths):
    hashes={n:file_digest(p) for n,p in sorted(paths.items())}
    f=stage/(tag+'.SUMS');f.write_text(''.join(h+'  '+n+'\n' for n,(b,h) in hashes.items()),encoding='utf-8')
    data=dict(paths,SHA256SUMS=f);hashes['SHA256SUMS']=file_digest(f)
    listing=list_bytes([dict(path=n,bytes=b,sha256=h) for n,(b,h) in sorted(hashes.items())])
    zp=stage/(tag+'_'+D.name+'.zip')
    with zipfile.ZipFile(zp,'x',allowZip64=True) as arc:
        for n,p in sorted(data.items()):
            name_key(n);info=member(n);info.file_size=hashes[n][0];info._compresslevel=3
            if p.suffix=='.zip':info.compress_type=zipfile.ZIP_STORED
            with arc.open(info,'w',force_zip64=info.file_size>2**31) as wf,p.open('rb') as rf:shutil.copyfileobj(rf,wf,1<<20)
        arc.writestr(member(LIST_NAME),listing)
    assert tag!='CHAT_REVIEW' or zp.stat().st_size<=5000000
    checked=verify(zp,expected_sources=data)
    with tempfile.TemporaryDirectory(dir=stage) as dd:
        extracted=Path(dd)
        with zipfile.ZipFile(zp) as arc:
            assert arc.testzip() is None
            arc.extractall(path=extracted)
        assert (extracted/LIST_NAME).read_bytes()==listing
        for row in rows(extracted/LIST_NAME):
            assert file_digest(extracted/row['path'])==(int(row['bytes']),row['sha256'])
        d=read(extracted/'results/decision.json');assert d['M0_M6']=='HOLD' and not any(d['new_execution_counts'].values())
        assert len(list((extracted/'figures/thesis_png').glob('F*.png')))==6
        checked.update(independent_extraction=True,all_extracted_files_match=True,CRC_and_source_verified=True,archive_payload_without_filelist=len(data))
    return zp,checked,listing
def main():
    assert not list(O.iterdir()) and not (D/'SHA256SUMS').exists()
    local=gather();oldcheck=read(R/'handoff/双包独立解压回执.json')['Windows_手动交接']
    previous=R/'handoff'/oldcheck['file'];assert sha(previous)==oldcheck['sha256']
    manifest=read(D/'experiment_manifest.json')
    for entry in manifest['sealed_products']:
        p=D/entry['path'];assert sha(p)==entry['sha256']
    full=dict(local);full['parent_evidence/ROBUST-01_Windows.zip']=previous
    full['parent_evidence/ROBUST-01_SHA256SUMS.txt']=R/'SHA256SUMS'
    want={'experiment_manifest.json','configs/final_selection.json','configs/design_protocol.json','candidate_paths/legs.json','continuous_certificates/common_check.json','figures/figure_manifest.json','configs/frozen_sources_fixed_AB.json'}
    review={n:p for n,p in local.items() if n in want or n.startswith(('reports/','figures/thesis_png/')) or n.startswith('results/') and p.stat().st_size<60000 and p.suffix in ('.csv','.json') or n.startswith('figures/numerical_sources/') and (n.endswith('_lineage.json') or p.stat().st_size<220000)}
    with tempfile.TemporaryDirectory(dir=O) as tmp:
        stage=Path(tmp);packages=[]
        for tag,selection in [('CHAT_REVIEW',review),('Windows_手动交接',full)]:
            zp,r,l=build(stage,tag,selection);packages.append((tag,zp,r,l))
        for tag,zp,r,l in packages:
            dest=O/zp.name;zp.rename(dest);(O/(tag+'_文件清单.csv')).write_bytes(l)
            (O/(zp.name+'.sha256')).write_text(r['sha256']+'  '+zp.name+'\n')
        write(O/'双包独立解压回执.json',{tag:r for tag,z,r,l in packages})
    with (D/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p in sorted(set(local.values())|set(O.iterdir())):f.write(sha(p)+'  '+p.relative_to(D).as_posix()+'\n')
    for ln in (D/'SHA256SUMS').read_text().splitlines():
        h,n=ln.split('  ',1);assert sha(D/n)==h
    print((O/'双包独立解压回执.json').read_text())
if __name__=='__main__':main()
