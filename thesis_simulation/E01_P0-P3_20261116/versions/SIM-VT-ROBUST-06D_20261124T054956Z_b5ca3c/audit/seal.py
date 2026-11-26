"""Seal this research version and verify independently extracted payloads. No simulation imports."""
from pathlib import Path
import csv,hashlib,json,tempfile,zipfile,subprocess,sys
from io06d import ROOT,sha,get
out=ROOT/'handoff'
assert get(ROOT/'audit/final_readback.json')['status']=='PASS'
assert get(ROOT/'experiment_manifest.json')['result']=='FIRST_INTEGRATION_BLOCKED'
assert not (ROOT/'SHA256SUMS').exists() and not any(out.iterdir())
def manifest(data):
    return ''.join(value+'  '+name+'\n' for name,value in sorted(data.items())).encode('utf-8')
def write_list(p,records):
    with p.open('x',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['file','bytes','sha256']);writer.writerows(records)
allfiles=[p for p in ROOT.rglob('*') if p.is_file() and p.relative_to(ROOT).parts[0]!='handoff']
assert not any(p.is_symlink() or '__pycache__' in p.parts or p.suffix=='.pyc' for p in allfiles)
payload={p.relative_to(ROOT).as_posix():sha(p) for p in allfiles}
rootlist=manifest(payload)
packs=[]
with tempfile.TemporaryDirectory(prefix='seal_',dir=out) as tmp:
    stage=Path(tmp);(stage/'SHA256SUMS').write_bytes(rootlist)
    payload['SHA256SUMS']=sha(stage/'SHA256SUMS')
    def source(name):return stage/name if name=='SHA256SUMS' else ROOT/name
    review={name:h for name,h in payload.items() if not name.startswith('audit/portable_inputs/') and name not in ['nonlinear_invariance/extended_graph.npz','admission/finite_energy_bounds.npz']}
    assert set(review)<set(payload) and 'terminal_sets/selected_membership.npz' in review
    for tag,caption,entries in [('complete','Windows_手动交接',payload),('review','CHAT_REVIEW',review)]:
        bundle=stage/(caption+'_'+ROOT.name+'.zip')
        package_manifest=manifest(entries)
        with zipfile.ZipFile(bundle,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6,allowZip64=True) as z:
            for name in sorted(entries):z.write(source(name),arcname=name)
            z.writestr('PACKAGE_SHA256SUMS',package_manifest)
        assert tag!='review' or bundle.stat().st_size<=5_000_000
        with tempfile.TemporaryDirectory(dir=stage,prefix='unpacked_'+tag+'_') as td:
            dest=Path(td)
            with zipfile.ZipFile(bundle) as z:
                assert z.testzip() is None and len(z.namelist())==len(entries)+1
                assert set(z.namelist())==set(entries)|{'PACKAGE_SHA256SUMS'}
                z.extractall(dest)
            assert (dest/'PACKAGE_SHA256SUMS').read_bytes()==package_manifest
            checks=[subprocess.check_output([sys.executable,'-B',str(dest/s),*opts],text=True).strip() for s,opts in [
                ('audit/verify_package.py',['--root',str(dest)]),('supervisor_integration/final_review.py',[]),('phase2_preparation/check_dataset.py',['--self-test'])]]
            assert 'certified complete 0' in checks[1] and '986' in checks[1]
            files={p.relative_to(dest).as_posix():p for p in dest.rglob('*') if p.is_file()}
            assert set(files)==set(entries)|{'PACKAGE_SHA256SUMS'}
            actual={name:sha(p) for name,p in files.items()}
            assert all(actual[n]==h==sha(source(n)) for n,h in entries.items())
            write_list(stage/(caption+'_文件清单.csv'),[(n,files[n].stat().st_size,h) for n,h in sorted(actual.items())])
        digest=sha(bundle); (stage/(bundle.name+'.sha256')).write_bytes(manifest({bundle.name:digest}))
        packs.append(dict(scope=tag,file=bundle.name,bytes=bundle.stat().st_size,sha256=digest,payload_files=len(entries),archive_members=len(entries)+1,
                          fresh_extraction_directory=True,crc_errors=0,sha_mismatches=0,extra_or_missing_members=0,verified_outputs=checks))
    (stage/'双包独立解压回执.json').write_text(json.dumps(dict(status='PASS',verification_platform='Linux; each portable verifier ran in a fresh extracted tree',archives=packs),ensure_ascii=False,indent=2)+'\n')
    selected=[p for p in stage.iterdir() if p.name!='SHA256SUMS']
    (stage/'HANDOFF_SHA256SUMS').write_bytes(manifest({p.name:sha(p) for p in selected}))
    (stage/'SHA256SUMS').rename(ROOT/'SHA256SUMS')
    for p in list(stage.iterdir()):
        if (out/p.name).exists():raise FileExistsError(p.name)
        p.rename(out/p.name)
for pack in packs:print(pack['scope'],pack['file'],pack['bytes'],pack['archive_members'],pack['sha256'])
