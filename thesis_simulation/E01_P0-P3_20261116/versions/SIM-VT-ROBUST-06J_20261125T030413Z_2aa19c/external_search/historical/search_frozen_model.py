from integrity import ROOT, write_json, sha
from zipfile import ZipFile, is_zipfile
from pathlib import Path
import hashlib,json,re,io
D=Path(r"D:\成信研究生院\论文写作辅助工具\大论文写作\ubuntu文件供codex使用\交接包")
F=ROOT/'full'
q=json.loads((F/'atomic_preflight/qualification_receipt.json').read_bytes())
want=q['mjb_sha256']
lib=q['actual_library_sha256']
m=json.loads((ROOT/'inventory.json').read_bytes())['full']
content_hits=[k for k,v in m.items() if v['sha256'] in (want,lib)]
loose=[]
for p in sorted([*D.iterdir(),*ROOT.parent.glob('review_SIM_VT_ROBUST_06*')]):
    if p.is_file() and (p.suffix.lower()=='.mjb' or re.search('(model|compiled).*[.]bin$',p.name,re.I)):
        loose.append(dict(path=str(p),sha256=sha(p)))
    elif p.is_dir() and (p.name.startswith('review_SIM_VT_ROBUST_06') or 'ROBUST-06' in p.name):
        for g in p.rglob('*'):
            if g.is_file() and (g.suffix.lower()=='.mjb' or re.search('(model|compiled).*[.]bin$',g.name,re.I)):
                loose.append(dict(path=str(g),sha256=sha(g)))
archives=[]
history=[]
nested_seen=set()
candidate=[]; hits=[]; manifests=[]; dependency_hits={}
dependencies=set(json.loads((F/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json').read_bytes())['dependencies'].values())
def scan(z,label,scope,depth):
    for i in z.infolist():
        if i.is_dir(): continue
        name=i.filename
        base=Path(name).name
        with z.open(i) as stream:
            val=hashlib.file_digest(stream,'sha256').hexdigest()
        ref=label+'!'+name
        if val in dependencies: dependency_hits.setdefault(val,[]).append(ref)
        if val in (want,lib): hits.append(dict(path=ref,sha256=val,bytes=i.file_size))
        if re.search(r'[.]mjb$|(?:model|compiled).*\.bin$|libmujoco[.]so.*$',base,re.I):
            candidate.append(dict(path=ref,sha256=val,bytes=i.file_size))
        if name.endswith('controller_integration/static_uy14kcao/result.json'):
            x=json.loads(z.read(i))
            history.append(dict(path=ref,sha256=val,compiled_mjb_sha256=x.get('compiled_mjb_sha256'),related_keys=[n for n in x if 'mjb' in n],
                                related_values={n:x[n] for n in x if 'mjb' in n}))
        if base.endswith('SHA256SUMS') and i.file_size<1500000:
            for ln in z.read(i).decode('utf-8-sig',errors='replace').splitlines():
                if ln.lower().startswith(want):manifests.append(dict(path=ref,line=ln))
        if depth<2 and base.lower().endswith('.zip') and ('06' in base) and val not in nested_seen:
            # Direct historical handoffs and their named nested 06-series evidence archives.
            nested_seen.add(val)
            raw=z.read(i)
            if is_zipfile(io.BytesIO(raw)):
                with ZipFile(io.BytesIO(raw)) as zz:
                    archives.append(dict(path=ref,sha256=val,members=len(zz.infolist()),scope='nested'))
                    scan(zz,ref,'nested',depth+1)
for p in sorted(D.iterdir()):
    if not p.is_file() or not re.search(r'SIM-VT-ROBUST-06(?:-PREP|[A-H])_',p.name) or p.suffix.lower()!='.zip':continue
    digest=sha(p)
    if digest in nested_seen: 
        archives.append(dict(path=str(p),sha256=digest,members=None,scope='already scanned same SHA-256 in nested or direct copy'))
        continue
    nested_seen.add(digest)
    with ZipFile(p) as z:
        archives.append(dict(path=str(p),sha256=digest,members=len(z.infolist()),scope='exact version in handoff directory'))
        scan(z,str(p),'direct',0)
result=dict(required_path=q['mjb_file_required'],mjb_sha256=want,library_sha256=lib,unpacked_current_identity_hits=content_hits,scanned=archives,
            filename_candidates=candidate,exact_digest_hits=hits,loose_candidates=loose,manifest_direct_hits=manifests,history=history,dependency_hits=dependency_hits)
write_json('mjb_search_receipt.json',result)
print(json.dumps(dict(archives=len(archives),members=sum(a['members'] or 0 for a in archives),filename_candidates=candidate,exact=hits,loose=loose,history=history,manifest_hits=manifests,dependencies_found=len(dependency_hits)),ensure_ascii=False))
