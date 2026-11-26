"""Create dependency-explicit research and CHAT_REVIEW ZIPs with independent readback."""
import argparse
import csv
import hashlib
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import zipfile

from make_windows_handoff import LIST_NAME, file_digest, make, verify, list_bytes, member, name_key

CACHE_NAMES={'__pycache__','pycache','.git','.pytest_cache','cache','.mypy_cache'}
READBACK='audit/standalone_release_readback.json'
AUDITOR='source/verify_q03_release.py'
MANIFEST='audit/release_readback_inputs.json'


def sha(path):
    return file_digest(path)[1]


def save(p,value):
    with p.open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def basic(root,mode,author):
    cmd=[sys.executable,'-I','-B',str(author),'--root',str(root),'--mode',mode]
    return json.loads(subprocess.run(cmd,cwd=root,check=True,capture_output=True).stdout)


def scope(root,omit_handoff):
    for p in root.rglob('*'):
        relative=p.relative_to(root)
        if (p.is_symlink() or not p.is_file() or relative.as_posix()=='SHA256SUMS'
                or set(relative.parts)&CACHE_NAMES or omit_handoff and relative.parts[0]=='handoff'
                or p.suffix in ('.pyc','.pyo')):
            continue
        name_key(relative.as_posix())
        yield relative.as_posix()


def audit_extracted(bundle,listing,author,recorded,mode):
    verification=verify(bundle,listing)
    with tempfile.TemporaryDirectory(prefix='q03_verify_',dir='/tmp') as tmp:
        test=Path(tmp)
        expected={}
        with listing.open(encoding='utf-8-sig',newline='') as stream:
            for row in csv.DictReader(stream):
                expected[row['path']]=(int(row['bytes']),row['sha256'])
        with zipfile.ZipFile(bundle) as archive:
            assert set(archive.namelist())==set(expected)|{LIST_NAME}
            for key in archive.namelist():
                name_key(key)
                piece=test/PurePosixPath(key)
                piece.parent.mkdir(parents=True,exist_ok=True)
                with archive.open(key) as i,piece.open('xb') as o:
                    shutil.copyfileobj(i,o,1024*1024)
        assert (test/LIST_NAME).read_bytes()==listing.read_bytes()
        assert all(file_digest(test/path)==meta for path,meta in expected.items())
        assert file_digest(test/AUDITOR)==file_digest(author)
        assert basic(test,mode,author)==recorded
    return dict(status='INDEPENDENT_EXTRACTION_AND_READBACK_PASS',mode=mode,
        file=bundle.name,bytes=verification['bytes'],sha256=verification['sha256'],
        payload_files=verification['verified_payload_files'],
        embedded_listing_sha256=verification['manifest_sha256'],
        requires_parent_provenance_for_raw_sensor_replay=True,
        new_simulation_inference_or_hardware=0)


def chat(root,full_listing):
    chosen=json.loads((root/MANIFEST).read_bytes())
    files={MANIFEST,AUDITOR,'README_Windows手动交接.md','results/acceptance.json',
           'reports/SIM-VT-QUALITY-03_验收报告.md','reports/metadata_corrections.md','configs/parent_versions.json',
           'source_snapshot/minimal_change/Q2.patch','audit/visual_source_recovery.json','experiment_manifest.json'}
    files.update(chosen[k]['path'] for k in ('baseline','candidate_config','candidate_source','paired_scores','policy_metrics'))
    files.update(x['path'] for x in chosen['frozen_visual'])
    files.update(p.relative_to(root).as_posix() for p in (root/'figures/thesis_png').glob('*.png'))
    files.update(p.relative_to(root).as_posix() for p in (root/'reports').glob('*诊断*.md'))
    files.update(x for x in chosen.get('review_extras',[]) if (root/x).is_file())
    with full_listing.open(encoding='utf-8-sig',newline='') as stream:
        full={r['path']:r['sha256'] for r in csv.DictReader(stream)}
    handoff=root/'handoff'
    bundle=handoff/f'CHAT_REVIEW_{root.name}.zip'
    listing=handoff/'CHAT_REVIEW_文件清单.csv'
    with tempfile.TemporaryDirectory(prefix='q03_review_',dir='/tmp') as t:
        stage=Path(t)
        lineage=[]
        for name in sorted(files):
            selected=root/name
            target=stage/name
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(selected,target)
            actual=sha(target)
            assert full[name]==actual,name
            lineage.append(dict(local_path=name,full_relative_path=name,full_content_sha256=actual,
                                handling='UNCHANGED_FROM_NEW_FULL_RELEASE'))
        with (stage/'来源对应表.csv').open('x',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,lineage[0].keys());w.writeheader();w.writerows(lineage)
        recorded=basic(stage,'chat',root/AUDITOR)
        save(stage/'审阅复算.json',recorded)
        paths=sorted(p.relative_to(stage).as_posix() for p in stage.rglob('*') if p.is_file())
        entries=[]
        with zipfile.ZipFile(bundle,'x') as z:
            for name in paths:
                n,h=file_digest(stage/name)
                entries.append({'path':name,'bytes':n,'sha256':h})
                info=member(name)
                info.file_size=n
                with (stage/name).open('rb') as i,z.open(info,'w') as o:
                    shutil.copyfileobj(i,o,1024*1024)
            embedded=list_bytes(entries)
            z.writestr(member(LIST_NAME),embedded)
        size,digest=file_digest(bundle)
        assert size <= 5_000_000,size
        listing.write_bytes(embedded)
        receipt=audit_extracted(bundle,listing,root/AUDITOR,recorded,'chat')
    save(handoff/'CHAT_REVIEW_独立解压核验.json',receipt)
    bundle.with_name(bundle.name+'.sha256').write_text(f'{digest}  {bundle.name}\n',encoding='utf-8')
    return receipt


def seal(root):
    out=root/'handoff'
    assert not list(out.iterdir()) and not (root/'SHA256SUMS').exists()
    full_causal=basic(root,'full',root/AUDITOR)
    save(root/READBACK,full_causal)
    full=make(root,sorted(scope(root,True)),[])
    full_zip=out/full['file']
    listing=out/LIST_NAME
    one=audit_extracted(full_zip,listing,root/AUDITOR,full_causal,'full')
    save(out/'独立解压核验.json',one)
    two=chat(root,listing)
    save(out/'交接汇总.json',dict(full=one,chat=two,both_audits_passed=True,raw_parent_data_packaged=False))
    covered=sorted(scope(root,False))
    checksum=root/'SHA256SUMS'
    with checksum.open('x',encoding='utf-8',newline='\n') as f:
        for name in covered:
            f.write(f'{sha(root/name)}  {name}\n')
    subprocess.run(['sha256sum','-c','--quiet',str(checksum)],check=True,cwd=root)
    print(json.dumps(dict(full=one,chat=two,ssd_checked_files=len(covered)),ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    seal(a.root.resolve(strict=True))
