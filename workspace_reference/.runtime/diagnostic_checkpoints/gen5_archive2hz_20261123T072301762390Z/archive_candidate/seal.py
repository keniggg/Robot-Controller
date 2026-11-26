from pathlib import Path
import hashlib,json,shutil,difflib
D=Path(__file__).resolve().parent;C=D/'candidate';O=Path('/tmp/gen5_wide_settle20.q46g_0z2');A=D/'original';N=D/'reviewed_new_source'
if not A.exists():shutil.copytree(O,A)
N.mkdir(exist_ok=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
f='continuous_rgb_retention.py';
if not (N/f).exists():shutil.copyfile(C/f,N/f)
assert sha(C/f)==sha(N/f)
b=json.loads((O/'source_binding.json').read_text())
for name in ('bounded_board_centering.py','bounded_wrist_response_diagnostic.py'):
 b[name]['candidate_sha256']=sha(C/name)
b[f]=dict(original_path=str(N/f),original_sha256=sha(N/f),candidate_sha256=sha(C/f),source_role='new isolated retention helper, frozen peer copy; no historical production original')
(C/'source_binding.json').write_text(json.dumps(b,indent=2)+'\n')
for k,v in b.items():assert sha(C/k)==v['candidate_sha256'] and sha(Path(v['original_path']))==v['original_sha256']
def paths(root):return sorted(p.name for p in root.iterdir() if p.is_file())
assert paths(O)==paths(A) and all(sha(O/k)==sha(A/k) for k in paths(A))
pairs=[k for k in paths(C) if not (A/k).exists() or sha(C/k)!=sha(A/k)]
assert set(pairs)=={'bounded_board_centering.py','bounded_wrist_response_diagnostic.py',f,'source_binding.json'}
diff=[]
for k in pairs:
 p=A/k
 diff.extend(difflib.unified_diff(p.read_text().splitlines(True) if p.exists() else [],(C/k).read_text().splitlines(True),fromfile='original/'+k if p.exists() else '/dev/null',tofile='candidate/'+k))
(D/'archive_only.patch').write_text(''.join(diff))
(D/'file_binding.json').write_text(json.dumps(dict(original=str(O),preserved=str(A),candidate=str(C),changes=pairs,original_sha256={k:sha(O/k) for k in paths(O)},candidate_sha256={k:sha(C/k) for k in paths(C)}),indent=2))
print(len(paths(O)),len(paths(C)),pairs,sha(C/'source_binding.json'))
