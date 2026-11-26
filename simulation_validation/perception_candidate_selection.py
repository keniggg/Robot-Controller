"""One reviewed full perception caller candidate, default off and data-selected."""
import json
import os
from pathlib import Path
import re

from .evidence import checked_path,reference
from .isolation import WORKSPACE

MANIFEST_KEY='perception_candidate_record'
KIND='isolated_unknown_perception_caller_candidate'
POLICY='rgb_valid_none_caller_v1'
SOURCE_DIRECTORY=Path(__file__).resolve().parent
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
ORIGINAL=WORKSPACE/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'
CANDIDATE=WORKSPACE/'.runtime/simulation_resume_r1017/staging_resume_r1449/rgb_valid_caller_candidate/scripts/unknown_tabletop_perception.py'
ORIGINAL_SHA='6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a'
CANDIDATE_SHA='e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858'
CHECKS=C/'rgb_valid_caller_checks_r1497/results.json'
CRITERIA=C/'rgb_valid_caller_plan_r1495/criteria.json'
EXECUTION_MANIFEST=C/'source_manifest_r1496.json'
PROOF_SHA={CHECKS:'84c37f24f2de1130c9361a20196552031583f02a7e873cd4b47a886a63fff567',
    CRITERIA:'2bcd1129caae3da933764e81f46237a18dce88923a6b83afde624a622dae5534',
    EXECUTION_MANIFEST:'37a53c3ca14eecef63878debcc091b0ad9aff31072cc9ee54b8e949fc98a3b58'}
EXPECTED_FILES=('test_measured_face_source_binding.py','test_measured_face_freeze_lock_independent.py',
    'test_measurement_live_binding_independent.py','test_unknown_rgb_validity.py','test_rgb_valid_caller_boundary.py')

def need(ok,message):
    if not ok:raise ValueError(message)

def exact_ref(value,manifest=None):
    need(isinstance(value,dict) and set(value)=={'path','sha256'}
         and isinstance(value['path'],str) and isinstance(value['sha256'],str)
         and re.fullmatch('[0-9a-f]{64}',value['sha256']) is not None,'exact perception source reference required')
    path=Path(value['path'])
    need(path.is_absolute() and path.resolve(strict=True)==path and path.is_file(),'canonical perception file required')
    checked_path(value)
    if manifest is not None:
        need(manifest.get('canonical_source_sha256',{}).get(str(path))==value['sha256'],
             'perception record/source not bound by manifest')
    return path

def accepted_checks():
    """Read the actual118-case source/import proof; never execute its tests."""
    original=dict(path=str(ORIGINAL),sha256=ORIGINAL_SHA)
    candidate=dict(path=str(CANDIDATE),sha256=CANDIDATE_SHA)
    exact_ref(original);exact_ref(candidate)
    for path,digest in PROOF_SHA.items():exact_ref(dict(path=str(path),sha256=digest))
    summary=json.loads(CHECKS.read_bytes());criterion=json.loads(CRITERIA.read_bytes())
    need(summary.get('all_passed') is True and summary.get('exact_collected_test_coverage') is True
         and type(summary.get('collected')) is int and summary['collected']==summary.get('executed')==118
         and all(summary.get(key)==0 for key in ('failures','errors','skipped','physical_steps'))
         and summary.get('hardware_connected') is False and summary.get('production_or_active_simulation_files_modified') is False
         and summary.get('source_manifest')==reference(EXECUTION_MANIFEST)
         and summary.get('criteria')==reference(CRITERIA),'accepted118 caller evidence differs')
    need(criterion.get('original_script')==original and criterion.get('source_manifest')==reference(EXECUTION_MANIFEST)
         and candidate in criterion.get('selected_files',[]) and criterion.get('production_or_active_simulation_files_modified') is False,
         'caller checks bind another original or candidate')
    shards=summary.get('shards',[]);need(len(shards)==5 and tuple(row['test_file'] for row in shards)==EXPECTED_FILES,
         'caller checks must cover exactly the reviewed five files')
    total=0
    for shard in shards:
        inventory=json.loads(exact_ref(shard['inventory']).read_bytes())
        isolation=json.loads(exact_ref(shard['isolation']).read_bytes())
        need(shard.get('passed') is True and shard.get('candidate_binding_verified') is True
             and shard.get('exact_collected_test_coverage') is True
             and all(shard.get(key)==0 for key in ('failures','errors','skipped'))
             and inventory.get('exitstatus')==0 and inventory.get('candidate_script')==candidate
             and inventory.get('original_script')==original and inventory.get('route_count')==1
             and inventory.get('spec_factory_restored') is True
             and inventory.get('candidate_callback_code_filename')==str(CANDIDATE)
             and isolation.get('passed') is True and isolation.get('returncode')==0
             and isolation.get('source_manifest_sha256')==reference(EXECUTION_MANIFEST)['sha256']
             and not isolation.get('source_changed') and not isolation.get('import_violations') and not isolation.get('boundary_attempts'),
             'caller tests did not actually import this candidate in clean isolation')
        routes=inventory.get('routes',[])
        need(routes==[dict(name='unknown_stream_test',requested_path=str(ORIGINAL),requested_sha256=ORIGINAL_SHA,
             actual_candidate_path=str(CANDIDATE),actual_candidate_sha256=CANDIDATE_SHA)],'caller exact test route differs')
        ids=inventory['collected_case_ids'];expected=inventory['expected_junit_ids']
        need(len(ids)==len(set(ids))==shard['executed'] and sorted(expected)==sorted(shard['actual_junit_ids']),
             'caller executed identities differ from actual collection')
        exact_ref(shard['junit']);total+=len(ids)
    need(total==118,'caller source proof omitted cases')
    return dict(targeted_checks=reference(CHECKS),targeted_criteria=reference(CRITERIA),
                check_execution_manifest=reference(EXECUTION_MANIFEST))

def record_for_current_runtime(storage_binding):
    """Fixed policy builder: no module/source-path argument, imports or writes."""
    proof=accepted_checks()
    return dict(schema=1,kind=KIND,policy=POLICY,enabled=True,
        original_source=dict(path=str(ORIGINAL),sha256=ORIGINAL_SHA),
        candidate_source=dict(path=str(CANDIDATE),sha256=CANDIDATE_SHA),
        source_files={str(SOURCE_DIRECTORY/name):reference(SOURCE_DIRECTORY/name)['sha256']
            for name in ('perception_candidate_selection.py','perception_process.py')},
        **proof,storage_binding=dict(storage_binding),candidate_changes_original_caller=True,
        original_application_deadlines_changed=False,source_message_bytes_or_stamps_changed=False,
        production_applied=False,hardware_connected=False,motion_authorized=False)

def selected_candidate(output,original_source):
    name=os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if name is None:return None
    path=Path(name)
    need(path.is_absolute() and path.resolve(strict=True)==path and path.stat().st_size<=16*1024**2,
         'canonical bounded perception manifest required')
    manifest=json.loads(path.read_bytes());selected=manifest.get(MANIFEST_KEY)
    if selected is None:return None
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','perception candidate requires kernel isolation')
    host=os.environ.get('INTEGRATED_HOST_NET_NS')
    need(host and host!=os.readlink('/proc/self/ns/net'),'perception candidate requires private network namespace')
    record_path=exact_ref(selected,manifest);need(record_path.stat().st_size<=32768,'bounded perception record required')
    record=json.loads(record_path.read_bytes())
    need(type(record.get('schema')) is int and record['schema']==1 and record.get('enabled') is True
         and record.get('candidate_changes_original_caller') is True
         and all(record.get(key) is False for key in ('original_application_deadlines_changed',
             'source_message_bytes_or_stamps_changed','production_applied','hardware_connected','motion_authorized')),
         'perception record boolean or scope types differ')
    need(record==record_for_current_runtime(record['storage_binding']),'perception record fixed role/proof differs')
    need(original_source==record['original_source'],'perception requested original source differs')
    for value in [record['original_source'],record['candidate_source'],
                  *[dict(path=p,sha256=h) for p,h in record['source_files'].items()]]:exact_ref(value,manifest)
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);destination=Path(output)
    need(root.is_absolute() and root.resolve(strict=True)==root and destination.is_absolute()
         and destination.resolve(strict=True)==destination and root in destination.parents,
         'perception candidate output escapes isolated owner')
    alias=json.loads((root/'storage_alias.json').read_bytes());binding=record['storage_binding'];stat=root.stat()
    need(binding.get('backend')=='ssd' and binding.get('filesystem_type')=='ext4'
         and isinstance(binding.get('filesystem_uuid'),str) and binding['filesystem_uuid']
         and alias.get('host_path')==str(root) and alias.get('physical_storage_binding')==binding
         and alias.get('same_physical_output') is True and alias.get('copy_or_fallback') is False
         and alias.get('device')==stat.st_dev and alias.get('inode')==stat.st_ino,
         'perception candidate actual SSD alias/binding differs')
    return Selection(selected,record)

class Selection:
    def __init__(self,record_ref,record):
        self.record_ref=dict(record_ref);self.record=record;self.source=dict(record['candidate_source']);self.verified=None
    def verify_import(self,module):
        need(self.verified is None,'perception candidate import verified twice')
        need(reference(Path(module.__file__).resolve())==self.source,'actual perception module is not selected candidate')
        callback=module.UnknownTabletopPerception._observation_measurement_request_cb
        need(Path(callback.__code__.co_filename).resolve()==Path(self.source['path']),
             'actual perception callback code source differs')
        self.verified=dict(actual_module_source=reference(Path(module.__file__).resolve()),
            callback_code_filename=callback.__code__.co_filename)
    def runtime_fields(self):
        need(self.verified is not None,'perception import has not been verified')
        return dict(perception_candidate=dict(record=self.record_ref,policy=POLICY,
            original_source=self.record['original_source'],candidate_source=self.source,**self.verified,
            targeted_checks=self.record['targeted_checks'],production_applied=False,hardware_connected=False))
