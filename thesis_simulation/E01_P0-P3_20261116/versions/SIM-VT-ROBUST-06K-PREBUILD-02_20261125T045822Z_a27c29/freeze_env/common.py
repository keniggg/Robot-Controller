"""Identity checks shared by the writer, read-only prebuild entry and negative controls."""
from hashlib import sha256
import json
from pathlib import Path

D=Path(__file__).resolve().parent
R=D.parent
K=R.parent/'SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e'
J=R.parent/'SIM-VT-ROBUST-06J_20261125T030413Z_2aa19c'
PINS={
 'source_freeze/source_freeze_manifest.json':'8d333c60941704c25f03b2450b0bd0115a0d4a6bb69d4e8ae301d61cd0abda70',
 'source_freeze/model_input_identity.json':'97ac6b4ae9786015b71b7d99cabffea918559800161cc27b11a993e90078e272',
 'build_isolation/environment_identity.json':'69a2f00564b308fc32d6cbf99d215e428a40504959f99630cb8a487a2d25e4e8',
 'model_structure/expected_from_source.json':'b8832398361e3f2c240e35b32bd643bca4986df8628fa21bee7d9013b001d80f',
 'tests/isolation/attempt_03/smoke_receipt.json':'2a59c078b5a1b1d8c76220e48b8abb13169cd38db9aa7dbd0100aba9adb97f7b',
}
def digest(b):return sha256(b).hexdigest()
def canonical(x):return json.dumps(x,sort_keys=True,separators=(',',':')).encode()
def require(ok,message):
    if not ok:raise ValueError(message)
def frozen(path,pin,size=None,kind='file'):
    content=Path(path).read_bytes()
    require(size is None or len(content)==size,kind+':SIZE')
    require(digest(content)==pin,kind+':SHA256')
    return content
def read_parent(n):return json.loads(frozen(K/n,PINS[n]))
def save(p,data):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('x',encoding='utf-8') as s:json.dump(data,s,ensure_ascii=False,indent=2);s.write('\n')
def copy_once(p,b):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('xb') as s:s.write(b)
def check_tool_file(r,kind):
    path=Path(r.get('path') or r['host_path'])
    require(str(path.resolve())==r['realpath'],kind+':RESOLVED_PATH')
    return frozen(path,r['sha256'],r['bytes'],kind)
