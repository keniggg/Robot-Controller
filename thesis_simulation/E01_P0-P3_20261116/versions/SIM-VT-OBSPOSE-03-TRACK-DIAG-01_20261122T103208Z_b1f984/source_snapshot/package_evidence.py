"""Package one sealed offline study for Windows and independently extract, hash-check, and read back both archives."""
import csv
import json
import os
import shutil
import tempfile
import zipfile
from pathlib import Path
from make_windows_handoff import file_digest, list_bytes, member, verify, name_key, LIST_NAME
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
O=D/'handoff'
def write_json(p,o):p.write_text(json.dumps(o,ensure_ascii=False,indent=2)+'\n')
def pick():
    sources={};aliases=[]
    for dirname,dirs,names in os.walk(D,followlinks=False):
        parent=Path(dirname)
        for n in list(dirs)+names:
            path=parent/n
            if path.is_symlink():
                t=path.resolve()
                aliases.append(dict(path=str(path.relative_to(D)),target=str(t),sha256=file_digest(t)[1] if t.is_file() else None))
        dirs[:]=[n for n in dirs if n not in {'handoff','mpl_cache','__pycache__','.cache','cache','pycache'} and not (parent/n).is_symlink()]
        for n in names:
            path=parent/n
            if path.is_file() and not path.is_symlink() and n!='SHA256SUMS' and not n.endswith(('.pyc','.pyo')):
                rel=path.relative_to(D).as_posix()
                try:name_key(rel)
                except ValueError:
                    import hashlib
                    alt='windows_short_paths/'+hashlib.sha256(rel.encode()).hexdigest()+path.suffix
                    aliases.append(dict(path=alt,target=rel,sha256=file_digest(path)[1]));rel=alt
                assert rel not in sources
                sources[rel]=path
    # Bring the parent raw trace and model geometry into the Windows full archive.
    # The SSD version references the original files through the source SHA ledger.
    # Prefix assignment keeps MJCF asset directories intact.
    derived=dict(sources)
    with (D/'raw/input_sha256.csv').open(encoding='utf-8-sig') as f:
        for i,row in enumerate(csv.DictReader(f)):
            path=Path(row['absolute_path']);assert file_digest(path)[1]==row['sha256']
            if row['role']=='OBSPOSE03 archive':rel='parent_OBSPOSE03/'+path.relative_to(P).as_posix()
            elif row['role']=='model':rel='parent_scene/model.xml'
            elif row['role']=='mesh':rel='parent_scene/assets/'+path.name
            else:rel='parent_sources/'+str(i)+'_'+path.name
            name_key(rel);derived[rel]=path;aliases.append(dict(path=rel,target=str(path),sha256=row['sha256']))
    for record in json.loads((D/'results/reference_native_readback.json').read_text())['batch_sources']:
        path=Path(record['path'])
        assert file_digest(path)[1]==record['sha256']
        name='parent_OBSPOSE03/'+path.relative_to(P).as_posix()
        derived[name]=path
        aliases.append(dict(path=name,target=str(path),sha256=record['sha256']))
    scene=P/'models/frozen_scene'
    for asset in sorted((scene/'assets').glob('*')):
        if asset.is_file():
            name='parent_scene/assets/'+asset.name
            if name not in derived:
                derived[name]=asset;aliases.append(dict(path=name,target=str(asset.resolve()),sha256=file_digest(asset)[1]))
    p=D/'raw/windows_sources.json'
    write_json(p,aliases)
    sources['raw/windows_sources.json']=derived['raw/windows_sources.json']=p
    return sources,derived
def pack(temp,label,paths):
    zpath=temp/(label+'_'+D.name+'.zip')
    hashes={n:file_digest(p) for n,p in sorted(paths.items())}
    checksum=temp/(label+'_sums')
    checksum.write_text(''.join(h+'  '+n+'\n' for n,(s,h) in hashes.items()),encoding='utf-8')
    files=dict(paths,SHA256SUMS=checksum);hashes['SHA256SUMS']=file_digest(checksum)
    entries=[dict(path=n,bytes=s,sha256=h) for n,(s,h) in sorted(hashes.items())];listing=list_bytes(entries)
    with zipfile.ZipFile(zpath,'w',allowZip64=True) as z:
        for n,p in sorted(files.items()):
            name_key(n);zi=member(n);zi.file_size=p.stat().st_size;zi._compresslevel=3
            with p.open('rb') as inp,z.open(zi,'w') as dest:shutil.copyfileobj(inp,dest,1<<20)
        z.writestr(member(LIST_NAME),listing)
    return zpath,files,listing
def independent(zpath,paths,listing,staging):
    receipt=verify(zpath,expected_sources=paths)
    with tempfile.TemporaryDirectory(dir=staging) as folder:
        dest=Path(folder)
        with zipfile.ZipFile(zpath) as z:z.extractall(dest)
        assert (dest/LIST_NAME).read_bytes()==listing
        with (dest/LIST_NAME).open(encoding='utf-8-sig') as f:
            for row in csv.DictReader(f):
                assert file_digest(dest/row['path'])==(int(row['bytes']),row['sha256'])
        study=json.loads((dest/'experiment_manifest.json').read_text())
        assert study['new_physical_steps']==study['new_trials']==study['new_exposures']==study['new_yolo_forwards']==study['hardware_connections']==0
        assert study['observed_source_groups']==1 and study['historical_formal_steps']==22835
        return dict(receipt,independent_extraction=True,all_extracted_payloads_sha256_checked=True)
def main():
    assert not list(O.iterdir()) and not (D/'SHA256SUMS').exists()
    local,full=pick()
    review_candidates={'candidate_trajectories/candidate_comparison.csv','candidate_trajectories/nominal/all_nominal.json','candidate_trajectories/error_bounds.json','candidate_trajectories/convex_all_route.json','candidate_trajectories/envelope/yaw_refinement.json','candidate_trajectories/plan/stop_actual_fcl.json'}
    chat={n:p for n,p in local.items() if n in review_candidates or n=='experiment_manifest.json' or n=='raw/input_sha256.csv' or n.startswith(('reports/','results/','configs/','figures/thesis_png/','figures/numerical_sources/','sensitivity/')) and p.stat().st_size<800000 or n=='figures/figure_manifest.json' or n.startswith(('tracking/','collision_analysis/')) and p.suffix in {'.csv','.json'} and p.stat().st_size<40000}
    with tempfile.TemporaryDirectory(dir=O) as folder:
        stage=Path(folder);completed=[]
        for name,chosen in [('CHAT_REVIEW',chat),('Windows_手动交接',full)]:
            z,s,l=pack(stage,name,chosen)
            if name=='CHAT_REVIEW':
                if z.stat().st_size>5000000:
                    small={k:v for k,v in chosen.items() if not k.startswith('figures/numerical_sources/') or v.stat().st_size<40000}
                    z,s,l=pack(stage,name,small)
                if z.stat().st_size>5000000:
                    z,s,l=pack(stage,name,{k:v for k,v in small.items() if not k.startswith('figures/thesis_png/')})
                assert z.stat().st_size<=5000000
            completed.append((name,z,independent(z,s,l,stage),l))
        for name,z,receipt,l in completed:
            z.rename(O/z.name);(O/(name+'_文件清单.csv')).write_bytes(l)
            (O/(z.name+'.sha256')).write_text(receipt['sha256']+'  '+z.name+'\n')
        write_json(O/'双包独立解压回执.json',{n:r for n,z,r,l in completed})
    with (D/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p in sorted(set(local.values())|set(O.iterdir())):
            f.write(file_digest(p)[1]+'  '+p.relative_to(D).as_posix()+'\n')
    for row in (D/'SHA256SUMS').read_text().splitlines():
        h,n=row.split('  ',1);assert file_digest(D/n)[1]==h
    print((O/'双包独立解压回执.json').read_text())
if __name__=='__main__':main()
