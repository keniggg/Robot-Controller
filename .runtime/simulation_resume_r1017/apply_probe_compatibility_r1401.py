"""Only adapt the constructed-input probe to the installed pytest version."""
import copy,json,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017'
old=C/'source_manifest_r1398.json';new=C/'source_manifest_r1401.json'
out=C/'production_loader_probe_correction_r1401'
p=B/'production_loader_real_probe_r1388.py'
assert not out.exists() and not new.exists()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
previous=json.loads(old.read_bytes())
assert all(reference(x)['sha256']==h for x,h in previous['canonical_source_sha256'].items())
raw=p.read_bytes();assert raw.count(b'import pytest\n')==1 and raw.count(b'pytest.MonkeyPatch()')==1
fixed=raw.replace(b'import pytest\n',b'from _pytest.monkeypatch import MonkeyPatch\n').replace(b'pytest.MonkeyPatch()',b'MonkeyPatch()')
storage,binding=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
(out/'before'/p.name).write_bytes(raw);(out/'proposal'/p.name).write_bytes(fixed)
source=copy.deepcopy(previous);h=reference(out/'proposal'/p.name)['sha256']
source['canonical_source_sha256'][str(p)]=h;source['retained_runtime_source_bindings'][str(p)]=h
write_new(new,source)
write_new(out/'criteria.json',dict(schema=1,previous_manifest=reference(old),source_manifest=reference(new),
    changed_sources=[str(p)],added_sources=[],before=reference(out/'before'/p.name),
    proposal=reference(out/'proposal'/p.name),failed_checks=reference(C/'production_loader_checks_r1399/results.json'),
    reason='installed pytest does not expose MonkeyPatch on public module; import existing internal helper used by fixtures',
    test_probe_only=True,algorithm_sources_unchanged=True,physical_parameters_unchanged=True,
    storage_binding=binding,helper=reference(__file__)))
assert p.read_bytes()==raw;p.write_bytes(fixed)
assert all(reference(x)['sha256']==v for x,v in source['canonical_source_sha256'].items())
write_new(out/'application_receipt.json',dict(complete=True,criteria=reference(out/'criteria.json'),
    source_manifest=reference(new),applied=reference(p),hardware_connected=False,physical_steps=0))
storage.validate(out,expected=binding)
print(json.dumps(dict(source_manifest=str(new),probe_sha256=h)))
