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
# Review copy carries human-readable reports, checks, figures and selected code.
review_prefixes=('reports/','results/','figures/','configs/','audit/','source/','tests/')
review_single={'experiment_manifest.json','SHA256SUMS','geometry/range_receipt.json','geometry/joint_limits.csv','geometry/reachable_boundary.csv','geometry/static_fcl_pairs.csv','geometry/source_hashes.json','models/stop_bench/scene_contract.json','owner_audit/control_interfaces.csv'}
summaries={n:h for n,h in sums.items() if n in review_single or (n.startswith(review_prefixes) and (root/n).stat().st_size<=450000) or (n.startswith(('measurement/','owner_audit/','isolation/')) and n.endswith(('.json','.csv')) and (root/n).stat().st_size<50000)}
assert {'source/verify_package.py','experiment_manifest.json','SHA256SUMS'}.issubset(summaries)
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
        subprocess.run([sys.executable,'-B',str(dest/'source/verify_package.py'),'--root',str(dest)],check=True)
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
