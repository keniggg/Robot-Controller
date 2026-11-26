"""Read a version-pinned subset of the official MuJoCo source for comparison with the installed ABI."""
import hashlib
import json
import subprocess
from pathlib import Path

out=Path(__file__).resolve().parent
commit='476599f8b6175ef5a3040c47ebb3cd99a83c5365'
repo='https://api.github.com/repos/google-deepmind/mujoco'
raw='https://raw.githubusercontent.com/google-deepmind/mujoco/'+commit+'/'
def fetch(url):
    return subprocess.check_output(['curl','--fail','--silent','--show-error','--retry','2',
                                     '--connect-timeout','8','--max-time','60',url])
tag=json.loads(fetch(repo+'/git/ref/tags/3.2.3'))
assert tag['object']['type']=='commit' and tag['object']['sha']==commit
tree=json.loads(fetch(repo+'/git/trees/'+commit+'?recursive=1'))
assert not tree['truncated']
blobs={i['path']:i for i in tree['tree'] if i['type']=='blob'}
paths=['LICENSE','include/mujoco/mjdata.h','include/mujoco/mjmodel.h','include/mujoco/mujoco.h',
       'src/engine/engine_support.c','src/engine/engine_forward.c','src/engine/engine_io.c',
       'src/xml/xml_native_reader.cc','src/engine/engine_callback.c','src/engine/engine_util_blas.c',
       'src/engine/engine_solver.c']
records=[]
for name in paths:
    data=fetch(raw+name)
    gitsha=hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()
    assert len(data)==blobs[name]['size'] and gitsha==blobs[name]['sha']
    target=out/'upstream_3.2.3'/name
    target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists(): assert target.read_bytes()==data
    else: target.write_bytes(data)
    records.append(dict(relative_path=name,url=raw+name,git_blob_sha1=gitsha,sha256=hashlib.sha256(data).hexdigest(),bytes=len(data)))
(out/'upstream_origin.json').write_text(json.dumps(dict(tag=tag['ref'],commit=commit,tree_request=repo+'/git/trees/'+commit+'?recursive=1',files=records),indent=2)+'\n')
