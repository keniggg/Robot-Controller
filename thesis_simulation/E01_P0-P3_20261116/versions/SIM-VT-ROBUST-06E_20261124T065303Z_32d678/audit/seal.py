"""Seal a finished version and verify both packages by independent disk extraction."""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import zipfile
from portable_verify import digest, portable_name

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'handoff'
OUT.mkdir(exist_ok=True)

def write_text(path, data):
    with path.open('x',encoding='utf-8',newline='\n') as stream:
        stream.write(data)

def checksums(files):
    return ''.join(h+'  '+name+'\n' for name,h in sorted(files.items()))

def review(name):
    p=Path(name)
    if name in ('SHA256SUMS','experiment_manifest.json'):
        return True
    group=p.parts[0]
    if group=='audit':
        return len(p.parts)==2 and p.suffix in ('.py','.csv','.json','.txt')
    if group in ('reports','admission','figures'):
        return True
    if group=='prefix_final_audit':
        return (p.suffix=='.json' or p.name in ('247_prefixes.csv','493_branches.csv','986_subcases.csv'))
    if group=='terminal_candidates':
        return p.suffix in ('.csv','.json') or p.name=='membership_A_R32.npz'
    if group=='nonlinear_invariance':
        return p.suffix=='.json'
    if group=='interval_branch_bound':
        return p.suffix in ('.json','.csv')
    if group in ('tests','controller_integration','bench_single_axis','phase2_data_preparation','wallclock_watchdog'):
        return len(p.parts)==2 and p.suffix in ('.json','.csv','.md')
    return False

def package(tag, members, scratch):
    zpath=OUT/(ROOT.name+'_'+tag+'.zip')
    assert not zpath.exists()
    tmp=scratch/(tag+'.zip')
    with zipfile.ZipFile(tmp,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6,allowZip64=True) as z:
        for name in sorted(members):
            z.write(ROOT/name,arcname=name)
        z.writestr('PACKAGE_SHA256SUMS',checksums(members))
    if tag=='CHAT_REVIEW' and tmp.stat().st_size>5000000:
        raise RuntimeError('review size '+str(tmp.stat().st_size))
    unpacked=scratch/tag
    unpacked.mkdir()
    with zipfile.ZipFile(tmp) as z:
        if z.testzip() is not None:
            raise ValueError('bad member CRC')
        if len(z.namelist()) != len(members)+1:
            raise ValueError('member count')
        for name in z.namelist():
            portable_name(name)
        z.extractall(unpacked)
    semantic=[]
    for script in ('portable_verify','readback'):
        output=subprocess.check_output([sys.executable,'-B',str(unpacked/'audit'/(script+'.py')),
                                        '--root',str(unpacked)],cwd=unpacked)
        semantic.append(json.loads(output))
    listname=OUT/(tag+'_文件清单.csv')
    with listname.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['path','bytes','sha256'])
        for name in sorted(set(members)|{'PACKAGE_SHA256SUMS'}):
            file=unpacked/name
            w.writerow([name,file.stat().st_size,digest(file)])
    tmp.rename(zpath)
    receipt=dict(filename=zpath.name,bytes=zpath.stat().st_size,sha256=digest(zpath),files_with_manifest=len(members)+1,
                 independent_extraction=True,crc='PASS',verification=semantic,file_list=listname.name)
    write_text(OUT/(zpath.name+'.sha256'),receipt['sha256']+'  '+zpath.name+'\n')
    return receipt

def main():
    inventory={}
    for p in sorted(ROOT.rglob('*')):
        rel=p.relative_to(ROOT)
        if rel.parts[0]=='handoff' or rel==Path('SHA256SUMS'):
            continue
        if p.is_symlink():
            raise ValueError('symlink '+str(rel))
        if p.is_file():
            name=rel.as_posix();portable_name(name)
            inventory[name]=digest(p)
    index=ROOT/'SHA256SUMS'
    if index.exists():
        if index.read_text(encoding='utf-8')!=checksums(inventory):
            raise ValueError('frozen inventory changed')
    else:
        write_text(index,checksums(inventory))
    inventory[index.name]=digest(index)
    with TemporaryDirectory(prefix='verify_',dir=OUT) as folder:
        scratch=Path(folder)
        receipts=[package('CHAT_REVIEW',{k:v for k,v in inventory.items() if review(k)},scratch),
                  package('WINDOWS_HANDOFF',inventory,scratch)]
    write_text(OUT/'双包独立解压回执.json',json.dumps(receipts,ensure_ascii=False,indent=2)+'\n')
    sums={p.name:digest(p) for p in OUT.iterdir() if p.is_file() and p.name!='HANDOFF_SHA256SUMS'}
    write_text(OUT/'HANDOFF_SHA256SUMS',checksums(sums))
    print(json.dumps(receipts,ensure_ascii=False))
if __name__=='__main__':
    main()
