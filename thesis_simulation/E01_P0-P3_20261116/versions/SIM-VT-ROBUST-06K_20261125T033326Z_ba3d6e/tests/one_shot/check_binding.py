"""Failure probes use a single plain-text fixture. Never start the release or acquire authority."""
import json,sys,tempfile,hashlib
from pathlib import Path
D=Path(__file__).resolve().parent;root=D.parents[1]
sys.path.insert(0,str(root/'one_shot_rebinding'))
from check_inputs import inspect,SCHEMA
actual={}
with tempfile.TemporaryDirectory(dir=D) as scratch:
    d=Path(scratch);p=d/'input';p.write_bytes(b'fixture only');(d/'link').symlink_to(p)
    template={'build_id':'fixture','relative_path':'input','sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
    for name,delta,expected in [('exact',{},[]),('wrong_epoch',{'build_id':'previous'},['test:different_build']),
        ('digest',{'sha256':'0'*64},['test:digest']),('missing',{'relative_path':'absent'},['test:missing_or_link']),
        ('traversal',{'relative_path':'../input'},['test:invalid_path']),('symlink',{'relative_path':'link'},['test:missing_or_link'])]:
        manifest={'schema':SCHEMA,'build_id':'fixture','bindings':{'test':{**template,**delta}}}
        result=inspect(d,manifest,['test'])
        assert result==expected,(name,result)
        actual[name]={'errors':result,'matches_expectation':True}
keys=json.loads((root/'one_shot_rebinding/dependencies.json').read_text())['required_evidence']
errors=inspect(root,json.loads((root/'one_shot_rebinding/release_draft.json').read_text()),keys)
assert len(errors)==1+len(keys)
with (D/'binding_receipt.json').open('x') as f:json.dump({'fixture':actual,'06K_draft_errors':errors,'draft_status':'BLOCKED',
    'scope':'presence, provenance and bytes only; no proof validation/permission'},f,indent=2)
