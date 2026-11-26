"""Copy sealed code and verify extra upstream blobs against the official commit tree."""
import concurrent.futures
import hashlib
import json
import subprocess
from pathlib import Path

HERE=Path(__file__).resolve().parent
PARENT=HERE.parent.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
PIN='476599f8b6175ef5a3040c47ebb3cd99a83c5365'
origin=json.loads((PARENT/'api_audit/upstream_origin.json').read_bytes())
assert origin['commit']==PIN
sealed={r['relative_path']:r for r in origin['files']}
base='https://raw.githubusercontent.com/google-deepmind/mujoco/'+PIN+'/'
tree_url=origin['tree_request']
def fetch(u):
    return subprocess.check_output(['curl','-fsSL','--retry','2','--connect-timeout','5','--max-time','30',u])
names=['src/engine/'+s+'.c' for s in ('engine_forward','engine_support','engine_solver','engine_passive','engine_core_smooth','engine_sensor','engine_core_constraint','engine_derivative','engine_util_solve','engine_io')]+['LICENSE','include/mujoco/mjdata.h','include/mujoco/mjmodel.h']
index=json.loads(fetch(tree_url))
assert not index['truncated'] and index['sha']==PIN
blobs={r['path']:r for r in index['tree'] if r['type']=='blob'}
def one(name):
    local=PARENT/'api_audit/upstream_3.2.3'/name
    if name in sealed:
        data=local.read_bytes()
        assert hashlib.sha256(data).hexdigest()==sealed[name]['sha256']
        source=str(local)
    else:
        data=fetch(base+name);source=base+name
    blob=hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()
    assert blob==blobs[name]['sha'] and len(data)==blobs[name]['size']
    dst=HERE/'upstream_3.2.3'/name
    dst.parent.mkdir(exist_ok=True,parents=True)
    if dst.exists(): assert dst.read_bytes()==data
    else:
        with dst.open('xb') as f:f.write(data)
    return dict(name=name,source=source,upstream=base+name,sha256=hashlib.sha256(data).hexdigest(),bytes=len(data),git_blob=blob)
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool: rows=list(pool.map(one,names))
with (HERE/'upstream_identity.json').open('x') as f:json.dump(dict(commit=PIN,tree=tree_url,files=rows),f,indent=2)
print(len(rows),'verified upstream blobs')
