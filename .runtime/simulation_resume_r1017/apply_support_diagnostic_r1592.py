"""Apply only the measured simulation diagnostic codec; no task launch."""
import argparse
import ast
import copy
import json
import os
from pathlib import Path
import sys

W=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info,BROKER,DISPATCH

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D=W/'.runtime/simulation_resume_r1017/staging_resume_r1578/support_cost_analysis'
OLD=C/'source_manifest_r1562.json';NEW=C/'source_manifest_r1592.json'
O=C/'support_diagnostic_plan_r1592'
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--component-sha256',required=True);args=parser.parse_args()
component_ref=reference(C/'support_diagnostic_component_r1588/results.json')
assert component_ref['sha256']==args.component_sha256
component=json.loads(checked_path(component_ref).read_bytes())
assert component['all_passed'] and component['performance_screen_passed']
assert component['executed']==component['collected']==26 and component['exact_collected_test_coverage']
assert not component['source_changed'] and component['fixture_bytes_unchanged']
criteria=json.loads(checked_path(component['criteria']).read_bytes())
assert criteria['preparation']==reference(D/'PREPARATION.json')
prep=json.loads((D/'PREPARATION.json').read_bytes())
source=json.loads(OLD.read_bytes());assert component['source_manifest']==prep['source_manifest']==reference(OLD)
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
assert source['production_unchanged'] is True
target=W/'simulation_validation/planning_diagnostics.py'
extra=W/'simulation_validation/support_diagnostic_codec.py'
candidate=checked_path(prep['candidate_diagnostic_source']);codec=checked_path(prep['candidate_codec_source'])
assert reference(target)==prep['baseline_diagnostic_source'] and not extra.exists()
a,b=ast.parse(target.read_bytes()),ast.parse(candidate.read_bytes())
ac=next(n for n in a.body if isinstance(n,ast.ClassDef));bc=next(n for n in b.body if isinstance(n,ast.ClassDef))
am={n.name:ast.dump(n) for n in ac.body if isinstance(n,ast.FunctionDef)}
bm={n.name:ast.dump(n) for n in bc.body if isinstance(n,ast.FunctionDef)}
assert am.keys()==bm.keys() and {k for k in am if am[k]!=bm[k]}=={'capture_observation_support'}
ac.body=[n for n in ac.body if not isinstance(n,ast.FunctionDef)]
bc.body=[n for n in bc.body if not isinstance(n,ast.FunctionDef)]
assert ast.dump(a)==ast.dump(b)
closed_ref=reference(C/'runtime_review_r1589/results.json');closed=json.loads(checked_path(closed_ref).read_bytes())
assert closed['source_manifest']==reference(OLD) and closed['cleanup_complete']
assert closed['original30_checks_passed'] and closed['clock_publication_candidate_full_phase_passed']
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert control['user_paused'] is False
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-clock-full-r1583.service',
 'simulation-render-data-r1582.service','simulation-clock-load-r1585.service']}
assert all(u.get('ActiveState') not in ('active','activating','deactivating') for u in units.values())
storage,binding=_storage(O,'ssd');assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
O.mkdir();(O/'before').mkdir();(O/'proposal').mkdir()
(O/'before'/target.name).write_bytes(target.read_bytes())
for src,name in [(candidate,target.name),(codec,extra.name)]:
 (O/'proposal'/name).write_bytes(src.read_bytes())
updated=copy.deepcopy(source)
updated['canonical_source_sha256'][str(target)]=reference(candidate)['sha256']
assert str(extra) not in updated['canonical_source_sha256']
updated['canonical_source_sha256'][str(extra)]=reference(codec)['sha256']
write_new(NEW,updated)
write_new(O/'criteria.json',dict(schema=1,previous_manifest=reference(OLD),source_manifest=reference(NEW),
 changed_sources=[str(target)],added_sources=[str(extra)],additional_declared_sources={},
 proposed_files=[dict(target=str(t),previous_sha256=source['canonical_source_sha256'].get(str(t)),
     proposal=reference(O/'proposal'/t.name)) for t in [target,extra]],
 closed_prior_task=closed_ref,component=component_ref,component_preparation=reference(D/'PREPARATION.json'),
 original_function_and_verdicts_preserved=True,physical_or_algorithm_parameters_changed=False,
 observer32_enabled=False,diagnostic_record_schema=2,host_decoder_ready=False,
 performance_scope='two frozen derived input recorder pairs only; full task speed not measured',
 no_automatic_physical_launch=True,maximum_physical_entries_in_this_application=0,
 continuation=control['continuation'],storage_binding=binding,old_owned_units=units,helper=reference(__file__)))
assert reference(target)==prep['baseline_diagnostic_source']
with extra.open('xb') as stream:stream.write(codec.read_bytes())
temporary=target.with_name('.planning_diagnostics_r1592.tmp')
with temporary.open('xb') as stream:
 stream.write(candidate.read_bytes());stream.flush();os.fsync(stream.fileno())
os.replace(temporary,target)
assert all(reference(p)['sha256']==h for p,h in updated['canonical_source_sha256'].items())
write_new(O/'application.json',dict(plan=reference(O/'criteria.json'),source_manifest=reference(NEW),
 targets=[reference(target),reference(extra)],all_source_hashes_verified=True,
 tests_after_application_pending=True,physical_task_started=False,production_unchanged=True))
storage.validate(O,expected=binding)
print(json.dumps(dict(source_manifest=reference(NEW),application=reference(O/'application.json'))))
