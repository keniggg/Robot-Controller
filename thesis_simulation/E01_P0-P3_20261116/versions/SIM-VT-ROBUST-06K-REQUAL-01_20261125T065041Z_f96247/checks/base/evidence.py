"""Single-attempt, read-only numerical evidence consumer. No model loader or actuator imports."""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import sys
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parent
BASIS = ROOT / "basis"
PINS = "78ddb4fdcb6f1114a878534f9bdbe9a0b8c667bd742a89592cd7672f884f71fe"
RECIPE = "d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32"
XML = "c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c"
STAGES = ("model_structure", "state_108", "fcl_85", "geometry_136", "terminal_set",
          "prefix_247", "timing_493", "inflight_986")

def require(test, reason):
    if not test:
        raise ValueError(reason)

def sha(data):
    return hashlib.sha256(data).hexdigest()

def strict_json(data):
    def unique(pairs):
        out = {}
        for k,v in pairs:
            require(k not in out, "duplicate JSON key")
            out[k] = v
        return out
    def reject(value):
        raise ValueError("nonfinite JSON value: " + value)
    return json.loads(data,object_pairs_hook=unique,parse_constant=reject)

def table(data):
    return list(csv.DictReader(io.StringIO(data.decode("utf-8-sig"))))

def write_bytes(p, data):
    with p.open('xb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())

def object_bytes(value):
    return (json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+"\n").encode()

def stamp():
    return datetime.now(timezone.utc).isoformat()

def basis(name):
    ledger=(BASIS/'pins.json').read_bytes()
    require(sha(ledger)==PINS,"frozen basis manifest mismatch")
    buf=(BASIS/name).read_bytes()
    require(sha(buf)==strict_json(ledger)[name]['sha256'],"frozen basis mismatch "+name)
    return buf

class Evidence:
    def __init__(self, path, signature, dest, stage, fixture):
        self.root=path.parent.resolve()
        self.recorded={}
        self.dest=dest
        self.stage=stage
        self.raw=path.read_bytes()
        write_bytes(dest/'submitted_manifest.json',self.raw)
        require(sha(self.raw)==signature,'INDEPENDENT_MANIFEST_PIN_MISMATCH')
        self.m=strict_json(self.raw)
        require(self.m['schema']=='06K-PREBUILD/post-build/v1' and self.m['mujoco_version']=='3.2.3','EVIDENCE_VERSION')
        self.build=self.m['build_id']
        require(isinstance(self.build,str) and self.build and self.m['mode']==('synthetic' if fixture else 'new_model'),'EVIDENCE_DOMAIN')
        require(self.m['xml_sha256']==XML and self.m['source_recipe_sha256']==RECIPE,'SOURCE_IDENTITY')
        self.model=self.m['model_sha256']
        require(sha(self.bytes('model_blob'))==self.model,'MODEL_BYTE_IDENTITY')
        origin=self.doc('origin')
        require(origin['scope']==('synthetic' if fixture else 'independently_reviewed_new_build') and
                origin['source_recipe_sha256']==RECIPE and origin['xml_sha256']==XML,'BUILD_ORIGIN')
        rec=self.doc('raw_'+stage)
        write_bytes(dest/'raw_stage_receipt.json',self.cache_raw)
        require(rec['stage']==stage and rec['mode']==self.m['mode'],'RAW_STAGE_IDENTITY')
        require(type(rec['producer_instance']) is str and rec['producer_instance'] and
                type(rec['postbuild_step_calls']) is int and rec['postbuild_step_calls']==0,'STAGE_SCOPE')
        self.rec=rec

    def bytes(self,key):
        require(key in self.m['files'],'MISSING_'+key.upper())
        entry=self.m['files'][key]
        name=entry['path']
        require(isinstance(name,str) and re.fullmatch(r'[A-Za-z0-9_./-]+',name) and
                '..' not in name.split('/') and not name.startswith('/'),'EVIDENCE_PATH')
        p=self.root/name
        require(p.resolve()==p and p.is_file(),'ABSENT_OR_LINK_'+key)
        buf=p.read_bytes()
        actual=sha(buf)
        self.recorded[key]={'path':name,'sha256':actual,'bytes':len(buf)}
        if key=='raw_'+self.stage and not (self.dest/'submitted_raw_stage.bin').exists():
            write_bytes(self.dest/'submitted_raw_stage.bin',buf)
        require(actual==entry['sha256'],'HASH_MISMATCH:'+key)
        return buf

    def doc(self,key):
        self.cache_raw=self.bytes(key)
        data=strict_json(self.cache_raw)
        require(data.get('build_id')==self.build and data.get('model_sha256')==self.model,'CROSS_BUILD:'+key)
        return data

def main(stage):
    cli=argparse.ArgumentParser(description="Verify a hash-pinned post-build evidence bundle. No model execution.")
    cli.add_argument('--manifest',type=Path,required=True)
    cli.add_argument('--manifest-sha256',required=True,help='from independent build reviewer')
    cli.add_argument('--ledger',required=True,type=Path,help='fixed persistent attempt ledger')
    cli.add_argument('--fixture',action='store_true',help='explicitly require synthetic evidence')
    a=cli.parse_args()
    if not re.fullmatch('[a-f0-9]{64}',a.manifest_sha256):
        print('INVALID_INDEPENDENT_MANIFEST_PIN',file=sys.stderr)
        return 2
    folder=a.ledger.resolve()/stage/a.manifest_sha256
    folder.parent.mkdir(parents=True,exist_ok=True)
    try:folder.mkdir()
    except FileExistsError:
        print('ATTEMPT_ALREADY_RESERVED_NO_RETRY',file=sys.stderr)
        return 3
    result={'stage':stage,'manifest_pin':a.manifest_sha256,'start_utc':stamp(),'fixture':a.fixture,
            'motion_permission':False,'real_model_calls':0}
    write_bytes(folder/'reserved.json',object_bytes(result))
    e=None
    try:
        require(not sys.flags.optimize,'PYTHON_OPTIMIZATION_FORBIDDEN')
        e=Evidence(a.manifest,a.manifest_sha256,folder,stage,a.fixture)
        from evaluate import evaluate
        result['values']=evaluate(stage,e)
        result['status']='FIXTURE_CONSISTENT' if a.fixture else 'PINNED_EVIDENCE_CONSISTENT'
    except Exception as exc:
        result['status']='BLOCKED'
        result['reason']=type(exc).__name__+': '+str(exc)
    result['end_utc']=stamp()
    if e is not None:result['input_bytes_read']=e.recorded
    write_bytes(folder/'result.json',object_bytes(result))
    payload=[p for p in sorted(folder.rglob('*')) if p.is_file()]
    write_bytes(folder/'SHA256SUMS',''.join(sha(p.read_bytes())+'  '+p.relative_to(folder).as_posix()+'\n' for p in payload).encode())
    print(json.dumps(result,ensure_ascii=True))
    return 1 if result['status']=='BLOCKED' else 0
