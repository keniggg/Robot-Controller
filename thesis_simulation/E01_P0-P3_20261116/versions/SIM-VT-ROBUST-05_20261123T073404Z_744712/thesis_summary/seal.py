"""Package the finished offline study and extract the two independent ZIPs for byte-level readback."""
import csv
import hashlib
import io
import json
import tempfile
import zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
out=root/'handoff'
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''): h.update(block)
    return h.hexdigest()
def manifest(rows):
    return ''.join(h+'  '+name+'\n' for name,h in sorted(rows.items())).encode('utf-8')
def dump(path,val):
    with path.open('x',encoding='utf-8') as f: json.dump(val,f,ensure_ascii=False,indent=2);f.write('\n')
def list_csv(path, rows):
    with path.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['relative_path','bytes','sha256']);w.writerows(rows)
if (root/'SHA256SUMS').exists(): raise RuntimeError('Already sealed')
files=sorted(p for p in root.rglob('*') if p.is_file() and p.relative_to(root).parts[0]!='handoff')
assert not any(p.is_symlink() for p in files)
sums={p.relative_to(root).as_posix():digest(p) for p in files}
(root/'SHA256SUMS').write_bytes(manifest(sums))
sums['SHA256SUMS']=digest(root/'SHA256SUMS')
review_geometry={n for n in sums if n.startswith('path_clearance/') and (n.count('/')==1 and n.endswith(('.json','.csv')) and (root/n).stat().st_size<200000)}
prefixes=('reports/','results/','segment_protocols/','figures/thesis_png/','figures/thesis_pdf/','figures/numerical_sources/','figures/figure_manifest','figures/plot_results.py','thesis_summary/','controller_audit/')
special={'experiment_manifest.json','SHA256SUMS','raw_index/history_summary.json','raw_index/trajectory_index.csv','tracking_error/original_box_exceedance.csv','stop_response/stop_metrics.csv','stop_response/stopped_scene_coverage.csv','stop_response/stopped_scene_join_lineage.csv','stop_response/finger_worktop_summary.csv','tests/software_and_replay_readback.json','tests/archival_replay/summary.json','path_clearance/nominal_segment_minima.csv','path_clearance/primary_paired_exact.csv','safety_supervisor/supervisor.py','tests/cases.json','path_clearance/plot_finger_readback.py','tests/test_supervisor.py','tests/test_stop_continuity.py','tests/synthetic_policy.json','safety_supervisor/replay.py'}
summaries={n:h for n,h in sums.items() if n.startswith(prefixes) or n in special or n in review_geometry}
assert special.issubset(summaries)
archives=[]
for key,names,tag in [('Windows_手动交接',sums,'complete'),('CHAT_REVIEW',summaries,'review')]:
    bundle=out/(key+'_'+root.name+'.zip')
    per_file='PACKAGE_SHA256SUMS'
    embedded=manifest(names)
    with zipfile.ZipFile(bundle,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for name in sorted(names): z.write(root/name,name)
        z.writestr(per_file,embedded)
    if tag=='review' and bundle.stat().st_size>=5000000: raise ValueError('Review ZIP must be under 5 MB')
    with tempfile.TemporaryDirectory(dir=out,prefix='verify_'+tag+'_') as tmp:
        dest=Path(tmp)
        with zipfile.ZipFile(bundle) as z:
            assert len(z.infolist())==len(names)+1
            assert set(z.namelist())==set(names)|{per_file}
            assert z.testzip() is None
            z.extractall(dest)
        assert (dest/per_file).read_bytes()==embedded
        extracted={n:digest(dest/n) for n in names}
        assert extracted==names
        assert all(h==digest(root/n) for n,h in names.items())
        assert {p.relative_to(dest).as_posix() for p in dest.rglob('*') if p.is_file()}==set(names)|{per_file}
        import subprocess,sys
        subprocess.run([sys.executable,'-B',str(dest/'thesis_summary/verify_package.py'),'--root',str(dest)],check=True)
        file_rows=[[n,(dest/n).stat().st_size,h] for n,h in sorted(names.items())]
        file_rows.append([per_file,len(embedded),digest(dest/per_file)])
    list_csv(out/(key+'_文件清单.csv'),file_rows)
    h=digest(bundle)
    (out/(bundle.name+'.sha256')).write_bytes(manifest({bundle.name:h}))
    archives.append(dict(scope=tag,file=bundle.name,bytes=bundle.stat().st_size,sha256=h,
        payload_files=len(names),archive_members=len(file_rows),unique_extraction=True,
        exact_extracted_paths=True,all_payload_sha256_equal_to_local=True,internal_manifest_bytes_verified=True,
        crc_errors=0,below_5000000_bytes=bundle.stat().st_size<5000000))
dump(out/'双包独立解压回执.json',{'archives':archives,'status':'PASS','same_directory_sha256_list':'HANDOFF_SHA256SUMS'})
(out/'HANDOFF_SHA256SUMS').write_bytes(manifest({p.name:digest(p) for p in out.iterdir() if p.is_file()}))
for i in archives: print(i['file'],i['bytes'],i['archive_members'],i['sha256'])
