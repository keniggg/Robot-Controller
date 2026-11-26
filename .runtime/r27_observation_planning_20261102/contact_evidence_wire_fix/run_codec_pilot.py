"""One original isolated run_file/reconcile invocation, explicitly a pilot."""
import hashlib, importlib.util, json, os, sys, time
from pathlib import Path
sys.dont_write_bytecode=True
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
F=B/'maintenance/r27_observation_planning_20261102/contact_evidence_wire_fix_20261104_r1'
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,d):p.write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
storage=select('ssd');binding=storage.validate(F)
output=storage.ros_log_root/'integrated_regression/contact_evidence_wire_codec_pilot_20261104_r2'
storage.validate(output,expected=binding)
assert not output.exists();output.mkdir()
release_path=B/'maintenance/r27_observation_planning_20261102/physical_static_contract_cache_manual_restart_20261104_r1/release.json'
release=json.loads(release_path.read_bytes())
source={name:sha(W/name) for name in release['source_sha256']}
write(output/'manifest.json',dict(source_sha256=source,
    canonical_source_sha256={str((W/name).resolve()):digest for name,digest in source.items()},
    storage_binding=binding,complete_scope_requested=False,jobs=1,
    scope='explicit single-file pilot; no complete inventory execution claimed'))
entry=W/'.runtime/verify_integrated_failure_repair.py'
assert sha(entry)==release['source_sha256'][str(entry.relative_to(W))]
spec=importlib.util.spec_from_file_location('_codec_pilot_original_runner',entry)
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
runner.E=B;runner.RUN_STORAGE=storage;runner.RUN_STORAGE_BINDING=binding
test='src/alicia_flexible_grasp_supervisor/tests/test_gen38_contact_evidence_wire.py'
start=time.monotonic();row=runner.run_file(0,test,output)
write(output/'worker_result.json',row)
expected,cases,boundary,bad,duplicates,skips,external=runner.reconcile([row],source)
counts={outcome:sum(c['call']==outcome for c in cases) for outcome in ('passed','failed','skipped')}
receipt=dict(schema=1,kind='isolated_single_file_codec_pilot_NOT_RELEASE',storage_binding=binding,
    runner=dict(path=str(entry),sha256=sha(entry)),script=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),
    selected_file=test,source_manifest=dict(path=str(output/'manifest.json'),sha256=sha(output/'manifest.json')),
    historical_inventory_source=dict(path=str(release_path),sha256=sha(release_path)),
    output=str(output),worker_result=dict(path=str(output/'worker_result.json'),sha256=sha(output/'worker_result.json')),
    affinity=sorted(os.sched_getaffinity(0)),workers=1,wall_sec=time.monotonic()-start,
    case_count=len(cases),counts=counts,case_results=cases,expected_case_ids=expected,
    errors=bad,duplicates=duplicates,collection_skips=skips,boundary_events=boundary,
    passed=row['exitcode']==0 and not bad and not duplicates and counts['failed']==0,
    complete_scope_requested=False,full_regression_passed=False,release_evidence=False)
path=F/'codec_pilot_r2.json';assert not path.exists();write(path,receipt)
print(json.dumps(dict(path=str(path),sha256=sha(path),counts=counts,case_count=len(cases),passed=receipt['passed'],errors=bad),ensure_ascii=False))
raise SystemExit(0 if receipt['passed'] else 1)
