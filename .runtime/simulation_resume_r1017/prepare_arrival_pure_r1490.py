"""Freeze four authorized component cases; no algorithm/physics execution."""
from pathlib import Path
import hashlib,importlib.util,json,os,sys,time
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.isolation import _storage
from simulation_validation.evidence import reference,write_new
B=W/'.runtime/simulation_resume_r1017';C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
PLAN=C/'arrival_pure_extract_plan_r1490';MANIFEST=C/'source_manifest_r1491.json';OUT=C/'arrival_pure_extract_r1492'
CAP=C/'link_r1482/experiments/arrival_capture_full_r1484/physics/production_graph/perception_process/arrival_input_capture'
BASE=C/'source_manifest_r1471.json';BASE_SHA='5d9cb0422da508855c5fa795bb2808feba02a822981ad056c008c71643eacfbb'
DRIVER=B/'staging_resume_r1449/arrival_pure_extract_replay/replay_extract_once.py';DRIVER_SHA='e70d3865917b14b4a20c0468befac87651039cb5fbae5981dab8c0b854c6c297'
EXTRACTOR=B/'staging_resume_r1449/arrival_evidence_extractor/extract_arrival_evidence.py';EXTRACTOR_SHA='b99efe1f7c6f347f4bc11ebfa33ddb5b0e1d164c71c7f89353c9b4aa9e206d74'
ANALYSIS=B/'staging_resume_r1449/rgb_valid_none_contract/ANALYSIS.json'
PRODUCER=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/rgbd_rectification.py'

def resources():
    m=dict(line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())
    return dict(at_ns=time.time_ns(),affinity=sorted(os.sched_getaffinity(0)),mem_available_bytes=int(m['MemAvailable'].split()[0])*1024,
        cpu_pressure=Path('/proc/pressure/cpu').read_text(),io_pressure=Path('/proc/pressure/io').read_text())

def main():
    assert reference(BASE)['sha256']==BASE_SHA and reference(DRIVER)['sha256']==DRIVER_SHA
    assert reference(EXTRACTOR)['sha256']==EXTRACTOR_SHA
    assert not MANIFEST.exists()
    storage,binding=_storage(PLAN,'ssd');other,otherbinding=_storage(OUT,'ssd');assert otherbinding==binding
    PLAN.mkdir();OUT.mkdir();(PLAN/'closed_input_byte_copies').mkdir()
    initial=resources();write_new(PLAN/'resources_before.json',initial)
    spec=importlib.util.spec_from_file_location('frozen_arrival_evidence_extractor',EXTRACTOR);extract=importlib.util.module_from_spec(spec);spec.loader.exec_module(extract)
    canonical=json.loads(BASE.read_bytes())['canonical_source_sha256'];errors=[];reader=extract.Reader(CAP,errors)
    configuration=CAP/'configuration.json';cfg=json.loads(configuration.read_bytes())
    assert cfg['observer_source']['sha256']==canonical[cfg['observer_source']['path']]
    refs={};entries=[];copies=[]
    for call_number,input_index,return_index in [(1,2,3),(2,37,38)]:
        input_path=CAP/('record_%04d.json'%input_index);return_path=CAP/('record_%04d.json'%return_index)
        ir=reference(input_path);rr=reference(return_path);inp=extract.load_json(input_path,expected=ir['sha256'])[0];ret=extract.load_json(return_path,expected=rr['sha256'])[0]
        assert inp['kind']=='freeze_measured_face_input' and ret['kind']=='freeze_measured_face_return'
        assert inp['structure']['freeze_call_index']==ret['structure']['freeze_call_index']==call_number
        assert inp['structure']['rgb_valid'] is None
        assert ret['structure']['actual_exception']==dict(type='MeasuredFaceUnavailable',message='measured_face_source_inputs_invalid')
        source=inp['structure']['source']['fields']
        roles=[('bgr',inp['structure']['bgr']),('whole_mask',inp['structure']['whole_mask'])]
        roles += [(name,source[name]) for name in ['raw_depth','intrinsics','transform','plane']]
        arrays={name:reader.array(inp,value) for name,value in roles}
        for name,field in [('bgr','rgb_sha256'),('whole_mask','whole_mask_sha256'),('raw_depth','depth_sha256')]:
            assert arrays[name]['c_order_array_sha256']==source[field]
        for ref in [ir,rr,*inp['arrays'].values()]:refs[ref['path']]=ref
        entries.append(dict(freeze_call_index=call_number,input_record=ir,return_record=rr,input_missing=False,return_missing=False,
            actual_exception=ret['structure']['actual_exception'],source_ns=source['source_ns'],source_id=source['source_id'],
            source_binding_sha256=source['binding_sha256'],actual_arrays=arrays,captured_rgb_valid=None))
    for path,ref in refs.items():
        original=Path(path);raw,actual=extract.read_file(original,expected=ref['sha256'])
        copied=PLAN/'closed_input_byte_copies'/original.name
        with copied.open('xb') as f:f.write(raw)
        assert reference(copied)['sha256']==ref['sha256']
        copies.append(dict(original=ref,copy=reference(copied),bytes=len(raw),record_internal_absolute_refs_preserved=True))
    # Only inspect the owned observer writer process already identified by its
    # load sampler. No process/service configuration or signal is changed.
    pids=[];sample=C/'performance_r1486/samples.jsonl'
    if sample.exists():
        last=json.loads(sample.read_text().splitlines()[-1]);pids=[x['pid'] for x in last.get('processes',[]) if x['role']=='simulation_validation.perception_process']
    open_writers=[]
    for pid in pids:
        folder=Path('/proc')/str(pid)/'fd'
        if not folder.exists():continue
        for fd in folder.iterdir():
            try:
                target=os.readlink(fd)
                if target not in refs:continue
                text=(folder.parent/'fdinfo'/fd.name).read_text();flags=int(next(line.split()[1] for line in text.splitlines() if line.startswith('flags:')),8)
                if flags&3:open_writers.append(dict(pid=pid,fd=int(fd.name),path=target,flags=flags))
            except FileNotFoundError:continue
    assert not open_writers
    for ref in refs.values():assert reference(ref['path'])==ref
    write_new(PLAN/'input_stability.json',dict(source=reference(configuration),original_records_and_arrays=list(refs.values()),
        byte_copies=copies,owned_perception_pids_checked=pids,open_writers=open_writers,stable_after_copy=True,
        observer_may_still_write_other_new_files=True,original_paths_not_modified=True))
    summary=write_new(PLAN/'verified_partial_summary.json',dict(schema=1,capture=str(CAP),fixed_source_manifest=reference(BASE),
        reference_integrity_passed=True,complete_observation=False,observer_whole_dataset_seal_not_required=True,
        partial_selected_closed_records_only=True,configuration=reference(configuration),freezes=entries,
        original_whole_observer_results_present_at_snapshot=(CAP/'results.json').exists()))
    semantics=[]
    for row in entries:
        semantics.append(write_new(PLAN/('freeze_%d_none_semantics.json'%row['freeze_call_index']),dict(
            kind='captured_none_means_full_rgb_valid_v1',input_record=row['input_record'],none_full_valid_semantics_confirmed=True,
            producer_function='rectification_rgb_valid_mask',producer_source=reference(PRODUCER),
            original_analysis=reference(ANALYSIS),scope='declared component-only None normalization; explicit validity arrays unchanged',
            no_caller_patch_executed=True,production_source_changed=False)))
    manifest=json.loads(BASE.read_bytes());manifest['previous_component_manifest']=reference(BASE)
    additions=[DRIVER,EXTRACTOR,Path(__file__).resolve(),BASE,ANALYSIS,PLAN/'verified_partial_summary.json',PLAN/'input_stability.json',
        *[Path(x['path']) for x in semantics],*[Path(x) for x in refs],*[Path(x['copy']['path']) for x in copies]]
    for path in additions:manifest['canonical_source_sha256'][str(path)]=reference(path)['sha256']
    write_new(MANIFEST,manifest);mref=reference(MANIFEST)
    cases=[]
    for row,semantics_ref in zip(entries,semantics):
        for variant in ['original_none','none_to_ones']:
            name='freeze_%d_%s'%(row['freeze_call_index'],variant);data=dict(schema=1,kind='pure_extract_measured_face_once_v1',frozen=True,
                maximum_original_extract_calls=1,depth_variant='captured_as_is',rgb_valid_policy='captured_as_is' if variant=='original_none' else 'none_to_full_valid_only_if_none',
                freeze_call_index=row['freeze_call_index'],verified_summary=summary,execution_manifest=mref,
                owner_or_source_clock_replayed=False,motion_authorized=False)
            if variant!='original_none':data['none_validity_semantics_evidence']=semantics_ref
            plan_ref=write_new(PLAN/(name+'.json'),data)
            cases.append(dict(name=name,plan=plan_ref,output=str(OUT/name),cpus=[0],timeout_sec=60,maximum_original_extract_calls=1))
    ready=0 in initial['affinity'] and initial['mem_available_bytes']>=6*1024**3
    criteria=dict(schema=1,kind='authorized_four_pure_extract_components',user_resume=reference(C/'resume_r1449/authorization.json'),
        root_delegated_authorization='freeze1/2 each original None and only None-to-ones; one worker CPU0; 60sec/case; no retry',
        source_manifest=mref,driver=reference(DRIVER),criteria_preparer=reference(__file__),storage_binding=binding,cases=cases,
        maximum_cases=4,maximum_workers=1,automatic_retry=False,initial_resources=initial,ready_resource_gate_at_freeze=ready,
        pre_execute_memory_floor_bytes=6*1024**3,active_physics_source_or_parameters_changed=False,
        baseline_expected_original_reason='measured_face_source_inputs_invalid',candidate_geometry_success_not_required=True,
        owner_or_clock_or_freeze_or_identity_or_task_acceptance_claimed=False)
    write_new(PLAN/'criteria.json',criteria);storage.validate(PLAN,expected=binding);storage.validate(OUT,expected=binding)
    print(json.dumps(dict(plan=str(PLAN),manifest=mref,outputs=str(OUT),resource_ready=ready,cases=len(cases))))

if __name__=='__main__':main()
