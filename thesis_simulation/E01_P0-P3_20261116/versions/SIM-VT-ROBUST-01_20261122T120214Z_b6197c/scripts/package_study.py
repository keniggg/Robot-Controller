"""Create independent Windows and chat review archives and check each extracted file against its source."""
import csv,json,os,shutil,tempfile,zipfile,hashlib
from pathlib import Path
from make_windows_handoff import file_digest,list_bytes,member,verify,name_key,LIST_NAME
from recover import D,P,T,dump,sha

O=D/'handoff'
def collect():
    files={};local={};aliases=[]
    for directory,dirs,names in os.walk(D,followlinks=False):
        base=Path(directory)
        for name in dirs+names:
            p=base/name
            if p.is_symlink():
                target=p.resolve();aliases.append(dict(local=str(p.relative_to(D)),source=str(target),sha256=sha(target) if target.is_file() else None))
        dirs[:]=[n for n in dirs if n not in {'handoff','cache','mpl_cache','__pycache__','pycache','.cache'} and not (base/n).is_symlink()]
        for name in names:
            p=base/name
            if p.is_symlink() or not p.is_file() or p.suffix in ('.pyc','.pyo') or name=='SHA256SUMS':continue
            rel=p.relative_to(D).as_posix();local[rel]=p
            try:name_key(rel)
            except ValueError:
                rel='windows_short_paths/'+hashlib.sha256(rel.encode()).hexdigest()+p.suffix
                aliases.append(dict(local=rel,source=str(p.relative_to(D)),sha256=sha(p)))
            assert rel not in files
            files[rel]=p
    # Include original physical observations, signed-control pairing, scene meshes, and planning identities in the large handoff.
    for i,row in enumerate(csv.DictReader((D/'raw/input_sha256.csv').open(encoding='utf-8-sig'))):
        p=Path(row['path']);assert sha(p)==row['sha256'];role=row['role']
        if role=='model':rel='original_model/model.xml'
        elif role=='mesh':rel='original_model/assets/'+p.name
        elif P in p.parents:rel='parents/OBSPOSE03/'+p.relative_to(P).as_posix()
        elif T in p.parents:rel='parents/TRACK_DIAG/'+p.relative_to(T).as_posix()
        else:rel=f'parents/mapped/{i:03d}_'+p.name
        if rel in files:assert files[rel].samefile(p)
        else:files[rel]=p
        aliases.append(dict(local=rel,source=str(p),sha256=row['sha256']))
    model_path=P/'models/frozen_scene/model.xml'
    assert model_path.is_file() and any(model_path.samefile(Path(r['path'])) for r in csv.DictReader((D/'raw/input_sha256.csv').open(encoding='utf-8-sig')))
    files['original_model/model.xml']=model_path
    aliases.append(dict(local='original_model/model.xml',source=str(model_path.resolve()),sha256=sha(model_path)))
    for p in sorted((P/'models/frozen_scene/assets').glob('*')):
        if p.is_file():
            name='original_model/assets/'+p.name
            if name not in files:
                files[name]=p;aliases.append(dict(local=name,source=str(p.resolve()),sha256=sha(p)))
    dest=D/'raw/windows_sources.json';dump(dest,aliases);files['raw/windows_sources.json']=local['raw/windows_sources.json']=dest
    return local,files
def small(n,p):
    return (n in ['experiment_manifest.json','raw/input_sha256.csv','candidate_poses/shortlist.json','figures/figure_manifest.json','models/scene_semantics.json','error_sets/definitions.json','error_sets/axis_bounds.csv','geometry/optical_stress_summary.csv','collision_analysis/endpoint_protocol.json','collision_analysis/endpoint_status.csv','collision_analysis/endpoint_categories.csv','collision_analysis/endpoint_proven_boxes.csv','collision_analysis/path_candidate_comparison.csv','collision_analysis/path_selection_evidence.json','collision_analysis/path_substep_SMALL_CORRECTION/final_empirical.json','collision_analysis/path_section_SMALL_CORRECTION/empirical_section.json','geometry/observability_comparison.csv'] or
        n.startswith(('reports/','results/','figures/thesis_png/')) and p.stat().st_size<1500000 or
        n.startswith('figures/numerical_sources/') and p.stat().st_size<320000)
def package(stage,label,paths):
    z=stage/(label+'_'+D.name+'.zip');entries=[];hashes={k:file_digest(v) for k,v in sorted(paths.items())}
    sums=stage/(label+'_sums');sums.write_text(''.join(h+'  '+n+'\n' for n,(b,h) in hashes.items()),encoding='utf-8')
    payload=dict(paths,SHA256SUMS=sums);hashes['SHA256SUMS']=file_digest(sums)
    listing=list_bytes([dict(path=k,bytes=b,sha256=h) for k,(b,h) in sorted(hashes.items())])
    with zipfile.ZipFile(z,'w',allowZip64=True) as f:
        for n,p in sorted(payload.items()):
            name_key(n);info=member(n);info.file_size=hashes[n][0];info._compresslevel=3
            with p.open('rb') as inp,f.open(info,'w',force_zip64=hashes[n][0]>2**31) as out:shutil.copyfileobj(inp,out,1<<20)
        f.writestr(member(LIST_NAME),listing)
    return z,payload,listing
def main():
    assert not list(O.iterdir()) and not (D/'SHA256SUMS').exists()
    local,full=collect();chat={n:p for n,p in local.items() if small(n,p)}
    with tempfile.TemporaryDirectory(dir=O) as tmp:
        stage=Path(tmp);ret=[]
        for label,files in [('CHAT_REVIEW',chat),('Windows_手动交接',full)]:
            z,payload,listing=package(stage,label,files)
            if label=='CHAT_REVIEW' and z.stat().st_size>5000000:
                z,payload,listing=package(stage,label,{n:p for n,p in files.items() if not n.startswith('figures/thesis_png/')})
            if label=='CHAT_REVIEW':assert z.stat().st_size<=5000000
            receipt=verify(z,expected_sources=payload)
            with tempfile.TemporaryDirectory(dir=stage) as t:
                root=Path(t)
                with zipfile.ZipFile(z) as f:f.extractall(root)
                assert (root/LIST_NAME).read_bytes()==listing
                for row in csv.DictReader((root/LIST_NAME).open(encoding='utf-8-sig')):
                    assert file_digest(root/row['path'])==(int(row['bytes']),row['sha256'])
                exp=json.loads((root/'experiment_manifest.json').read_text());assert exp['M0_M6']=='HOLD' and all(n==0 for n in exp['new_execution_counts'].values())
                receipt.update(independent_extraction=True,all_extracted_payloads_match_source=True)
            ret.append((label,z,receipt,listing))
        for label,z,receipt,listing in ret:
            z.rename(O/z.name);(O/(label+'_文件清单.csv')).write_bytes(listing)
            (O/(z.name+'.sha256')).write_text(receipt['sha256']+'  '+z.name+'\n')
        dump(O/'双包独立解压回执.json',{label:r for label,z,r,l in ret})
    with (D/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p in sorted(set(local.values())|set(O.iterdir())):f.write(sha(p)+'  '+p.relative_to(D).as_posix()+'\n')
    for h,n in (v.split('  ',1) for v in (D/'SHA256SUMS').read_text().splitlines()):assert sha(D/n)==h
    print((O/'双包独立解压回执.json').read_text())
if __name__=='__main__':main()
