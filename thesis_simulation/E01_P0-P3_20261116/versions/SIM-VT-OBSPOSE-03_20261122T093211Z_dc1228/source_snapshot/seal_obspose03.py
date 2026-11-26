"""Make and independently extract both Windows handoff archives. No simulator imports."""
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import hashlib
import io
import json
import os
import shutil
import zipfile
from make_windows_handoff import file_digest, member, list_bytes, LIST_NAME, verify, name_key

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'handoff'
CACHE = {'cache','pycache','__pycache__','.pytest_cache','mpl_cache','plot_cache','.cache','ultralytics_cache'}
def dump(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def scan():
    files,links,renamed = {},[],[]
    for parent,dirs,names in os.walk(ROOT,followlinks=False):
        directory=Path(parent)
        dirs[:]=sorted(n for n in dirs if n not in CACHE and not (directory==ROOT and n=='handoff'))
        for n in sorted(dirs+names):
            path=directory/n
            rel=path.relative_to(ROOT).as_posix()
            if path.is_symlink():
                target=path.resolve()
                links.append({'alias':rel,'source':str(target),'kind':'file' if target.is_file() else 'dir' if target.is_dir() else 'missing',
                              'file_sha256':file_digest(target)[1] if target.is_file() else None})
                continue
            if not path.is_file() or n.endswith(('.pyc','.pyo')) or rel=='SHA256SUMS':
                continue
            arc=rel
            try:
                name_key(arc)
            except ValueError:
                arc='portable_paths/'+hashlib.sha256(rel.encode()).hexdigest()[:20]+path.suffix
                renamed.append(dict(source=rel,member=arc))
            files[arc]=path
    return files,links,renamed

def pack(name,files,temp):
    arc=temp/name
    rows=[]
    for key,path in sorted(files.items()):
        size,sha=file_digest(path)
        rows.append(dict(path=key,bytes=size,sha256=sha))
    sums=temp/(name+'.payload')
    sums.write_text(''.join(f"{r['sha256']}  {r['path']}\n" for r in rows),encoding='utf-8')
    source=dict(files,SHA256SUMS=sums)
    size,sha=file_digest(sums)
    rows.append(dict(path='SHA256SUMS',bytes=size,sha256=sha))
    listing=list_bytes(rows)
    with zipfile.ZipFile(arc,'w',allowZip64=True) as z:
        for key,path in sorted(source.items()):
            info=member(key)
            info.file_size=path.stat().st_size
            info._compresslevel=3
            with path.open('rb') as i,z.open(info,'w') as o:
                shutil.copyfileobj(i,o,1<<20)
        z.writestr(member(LIST_NAME),listing)
    return arc,source,listing

def extract_checked(arc,source,listing,out):
    receipt=verify(arc,expected_sources=source)
    with TemporaryDirectory(dir=out) as tmp:
        dest=Path(tmp)
        with zipfile.ZipFile(arc) as z:
            z.extractall(dest)
        assert (dest/LIST_NAME).read_bytes()==listing
        for r in csv.DictReader(io.StringIO(listing.decode('utf-8-sig'))):
            assert file_digest(dest/r['path'])==(int(r['bytes']),r['sha256'])
        assert json.loads((dest/'experiment_manifest.json').read_text())['formal_motion_attempts'] <= 1
    return dict(receipt,independent_extraction=True,all_extracted_payloads_sha256_checked=True)
def main():
    if list(OUT.iterdir()) or (ROOT/'SHA256SUMS').exists():raise FileExistsError('already archived')
    files,links,renamed=scan()
    dependency=ROOT/'audit/external_dependencies.json'
    dump(dependency,dict(symlinks=links,portable_names=renamed,cache_directories_excluded=sorted(CACHE)))
    files[dependency.relative_to(ROOT).as_posix()]=dependency
    payloads={k:v for k,v in files.items() if k=='experiment_manifest.json' or k.startswith(('reports/','results/','figures/numerical_sources/')) and v.stat().st_size<=2_000_000 or k=='figures/figure_manifest.json'}
    # Retain the source receipts behind the most important CHAT_REVIEW claims.
    required=['experiment_manifest.json','audit/stop_decision.json','audit/parent_geometry_camera.json',
              'audit/detector_camera_identity.json','audit/formal_visual_counts.json','audit/formal_dispatch_once.json',
              'raw/physics/formal_001/trial_receipt.json','raw/physics/formal_001/predictions/seal.json',
              'raw/physics/formal_001/predictions/warmup.json','raw/physics/formal_001/isolation_result.json',
              'raw/physics/preflight_02/preflight.json','plans/native_reference_admission.json','configs/formal_dynamics_scope.json',
              'supervision/frame_scores.csv','supervision/branch_scores.csv']
    payloads.update({k:files[k] for k in required})
    extra=[k for k in sorted(files) if k.startswith(('figures/thesis_png/','source_snapshot/')) and files[k].suffix in ('.png','.py') and files[k].stat().st_size<600000]
    with TemporaryDirectory(dir=OUT) as staging:
        t=Path(staging)
        states=[]
        for tag,selected in [('CHAT_REVIEW',dict(payloads)),('Windows_手动交接',files)]:
            label=tag+'_'+ROOT.name+'.zip'
            if tag=='CHAT_REVIEW':
                selected.update({k:files[k] for k in extra})
            a,whole,listing=pack(label,selected,t)
            while tag=='CHAT_REVIEW' and a.stat().st_size>5_000_000 and extra:
                selected.pop(extra.pop(),None)
                a,whole,listing=pack(label,selected,t)
            if tag=='CHAT_REVIEW' and a.stat().st_size>5_000_000:raise ValueError('CHAT_REVIEW size')
            receipt=extract_checked(a,whole,listing,t)
            states.append((a,receipt,listing,tag))
        for a,receipt,listing,tag in states:
            a.rename(OUT/a.name)
            (OUT/(tag+'_文件清单.csv')).write_bytes(listing)
            (OUT/(a.name+'.sha256')).write_text(receipt['sha256']+'  '+a.name+'\n')
        dump(OUT/'双包独立解压回执.json',{tag:receipt for a,receipt,listing,tag in states})
    # External checksum names refer to paths on the actual SSD, including portable path aliases.
    items=set(files.values())|{p for p in OUT.iterdir() if p.is_file()}
    outer=ROOT/'SHA256SUMS'
    with outer.open('x',encoding='utf-8') as f:
        for p in sorted(items):
            f.write(file_digest(p)[1]+'  '+p.relative_to(ROOT).as_posix()+'\n')
    for line in outer.read_text().splitlines():
        h,name=line.split('  ',1)
        assert file_digest(ROOT/name)[1]==h
    print((OUT/'双包独立解压回执.json').read_text())
if __name__=='__main__': main()
