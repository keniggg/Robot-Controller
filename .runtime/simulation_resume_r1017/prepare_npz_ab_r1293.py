"""DRAFT stage-only NPZ comparison plan. Default describes; never runs A/B.

Root must copy this reviewed helper into B and wait for R1288 review/sealing.
All source staging is NEW B paths; source1281 and W runtime stay unchanged.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
STAGE=B/'npz_ab_r1293'
PLAN=C/'npz_ab_plan_r1293'
MANIFEST=C/'source_manifest_npz_ab_r1293.json'
OUTPUT=C/'npz_ab_component_r1294'
BASE=C/'source_manifest_r1281.json'
BASE_SHA='45784a029b006326ac67172114b1f2777cda809750fca177a60c38da0057c6d5'
MAIN=C/'link_r1286/experiments/gpu_render_task_r1288/physics'
REVIEW=C/'runtime_review_r1296/results.json'
TASK='simulation-gpu-render-task-r1288.service'
RUNNER=Path('/tmp/r1274_npz_ab_runner.py')
RUNNER_SHA='f4fc71f8c7cadd9f1b8008de08f490da05047c0a060d9403cc775c00fb7b01b7'
CANDIDATE=Path('/tmp/r1254_sensor_reuse_candidate/sensor_stream.py')
CANDIDATE_SHA='8c51cf557a651948d5bc2de84463b58158f331c7c62a31786116e553c0344f71'
TEMPLATE=Path('/tmp/r1274_npz_ab_criteria_template.json')
TEMPLATE_SHA='c54e4ad115c804b7d6331a6f1d036c14a54806e3d9a68699353b4d64a2b1853c'


def need(value,reason):
    if not value:raise ValueError(reason)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=('describe','stage'),nargs='?',default='describe')
    args=p.parse_args()
    if args.operation=='describe':
        print(json.dumps(dict(stage=str(STAGE),plan=str(PLAN),manifest=str(MANIFEST),output=str(OUTPUT),
            base=str(BASE),original_runner_reference_source='1263 retained only for three unchanged NPZ dependencies',
            starts_tests=False,physical_steps=0,cpus=[8],compute_sec=60,outer_timeout_sec=75),indent=2));return
    need(Path(__file__).resolve()==B/'prepare_npz_ab_r1293.py','copy reviewed helper to B before explicit stage')
    sys.path.insert(0,str(W))
    from simulation_validation.evidence import checked_path,reference,write_new
    from simulation_validation.isolation import _storage
    from simulation_validation.gpu_session_service import unit_info
    from simulation_validation.batch import resources
    def load(value):return json.loads(checked_path(value).read_bytes())
    def pause_gate():
        value=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
        req=reference(C/'deadline_r1236/request.json');request=load(req)
        need(value.get('user_paused') is False and value.get('timed_pause_request')==req
             and value.get('new_user_deadline')==request['deadline_epoch_sec'],'current pause/deadline binding changed')
        need(time.time()+90<request['deadline_epoch_sec'],'less than90seconds before requested pause')
        return dict(pause=reference(C/'checkpoint/PAUSED.json'),request=req,checked_utc_sec=time.time())
    pause=pause_gate()
    owner=unit_info(TASK)
    need(owner.get('ActiveState') in ('inactive','failed') and owner.get('MainPID')=='0','R1288 still active; staging prohibited')
    worker_ref=reference(MAIN/'worker_results.json');worker=load(worker_ref)
    need(worker.get('finalization_complete') is True and worker.get('finalization_exit_code')==0
         and type(worker.get('total_physical_steps')) is int and worker['total_physical_steps']>0,'R1288 is not durably sealed')
    review_ref=reference(REVIEW);review=load(review_ref)
    need(review.get('task_output')==str(MAIN) and review.get('cleanup_complete') is True
         and review.get('review_error') is None,'R1288 original independent review/cleanup not complete')
    base_ref=reference(BASE);need(base_ref['sha256']==BASE_SHA,'base1281 manifest changed')
    base=load(base_ref)
    need(base.get('schema')==1 and base.get('kind')=='simulation_validation_source_manifest'
         and base.get('production_unchanged') is True,'original isolation source schema differs')
    checked_path(base['production_audit'])
    need(all(reference(path)['sha256']==sha for path,sha in base['canonical_source_sha256'].items()),
         'current1281 source changed; never substitute stale1263 as isolation base')
    for source,sha in [(RUNNER,RUNNER_SHA),(CANDIDATE,CANDIDATE_SHA),(TEMPLATE,TEMPLATE_SHA)]:
        need(reference(source)['sha256']==sha,'reviewed draft bytes changed: '+str(source))
    template=load(reference(TEMPLATE))
    need(template['plan'] is None and template['source_manifest'] is None
         and [x['frame_index'] for x in template['inputs']]==[449,450,451,1500,3189]
         and template['cpus']==[8] and template['automatic_retry'] is False,'original unexecuted five-pair template differs')
    caps=template['caps']
    need(caps==dict(input_bytes=64*1024**2,decoded_bytes=128*1024**2,
        temporary_allocated_bytes=256*1024**2,wall_sec=60,single_append_sec=5,
        measured_trials=40,warmup_trials=10,negative_cases=16,total_append_calls=132),'finite NPZ comparison bounds differ')
    old=load(template['original_source_manifest']);input_source=load(template['input_run_source_manifest'])
    need(Path(template['original_source_manifest']['path'])==C/'source_manifest_r1263.json'
         and Path(template['input_run_source_manifest']['path'])==C/'source_manifest_r1231.json','historical three-source identities differ')
    for key in ('baseline_stream','evidence','unknown_packet'):
        binding=template['sources'][key];checked_path(binding)
        need(all(m['canonical_source_sha256'].get(binding['path'])==binding['sha256']
             for m in (base,old,input_source)),'NPZ dependency differs between1231/1263/1281')
    need(template['sources']['candidate_stream']==reference(CANDIDATE),'candidate source template changed')
    # Only tiny metadata is read here. NPZ hashes remain producer-declared until
    # the separately authorized runner actually validates every NPZ/readback.
    for frame in template['inputs']:
        pair=[]
        for side in ('public','derived'):
            binding=frame[side];meta=load(binding['metadata']);archive=Path(binding['archive']['path'])
            need(archive==Path(binding['metadata']['path']).with_name('sensor.npz') and archive.is_file()
                 and not archive.is_symlink() and archive.resolve()==archive
                 and meta['arrays_sha256']==binding['archive']['sha256'],'producer NPZ identity differs')
            pair.append({k:v for k,v in meta.items() if k!='arrays_sha256'})
        need(pair[0]==pair[1] and pair[0]['run_id']==template['run_id'],'source frame metadata differs')
    available=resources()
    need(8 in available['affinity'] and available['memory']['MemAvailable']>=1024**3,'singleCPU8/memory budget unavailable')
    need(not any(p.exists() for p in (STAGE,PLAN,MANIFEST,OUTPUT)),'new single-use staging/plan/output paths required; no overwrite')
    need(STAGE.parent==B and STAGE.resolve()==STAGE and not STAGE.is_symlink(),'new canonical project staging required')
    storage,binding=_storage(PLAN,'ssd')
    need(binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3','verified SSD identity differs')
    pause_gate();STAGE.mkdir();PLAN.mkdir()
    staged={}
    for name,source in [('npz_ab_runner.py',RUNNER),('candidate_sensor_stream.py',CANDIDATE)]:
        destination=STAGE/name
        with destination.open('xb') as stream:stream.write(source.read_bytes())
        need(reference(destination)['sha256']==reference(source)['sha256'],'staged code bytes differ')
        destination.chmod(0o444);staged[name]=reference(destination)
    manual=copy.deepcopy(base)
    additions={v['path']:v['sha256'] for v in staged.values()}
    need(not set(additions)&set(base['canonical_source_sha256']),'staging overwrites existing canonical source')
    manual['canonical_source_sha256'].update(additions)
    manual.update(manual_parent_source_manifest=base_ref,manual_runtime_source_bindings=additions,
        manual_runtime_scope='independent bounded sensor-file NPZ comparison only; no physical/control/Windows authority',
        manual_source_plan_path=str(PLAN/'criteria.json'))
    need({p:h for p,h in manual['canonical_source_sha256'].items() if p not in additions}==base['canonical_source_sha256']
         and len(manual['canonical_source_sha256'])==len(base['canonical_source_sha256'])+2,'manual source extension differs')
    manual_ref=write_new(MANIFEST,manual)
    plan_ref=write_new(PLAN/'criteria.json',dict(schema=1,kind='bounded_same_frame_npz_component_ab_plan',
        source_manifest=manual_ref,base_source_manifest=base_ref,staged_sources=staged,
        original_source_manifest=template['original_source_manifest'],input_run_source_manifest=template['input_run_source_manifest'],
        original_template=reference(TEMPLATE),template_rewritten_on_disk=False,
        frozen_inputs=template['inputs'],fault_configuration=template['fault_configuration'],fault_events=template['fault_events'],
        run_id=template['run_id'],input_sealed_worker=template['sealed_worker'],caps=caps,
        cpus=[8],numerical_threads=1,outer_timeout_sec=75,maximum_comparison_entries=1,automatic_retry=False,
        expected_actual_append_calls=131,public_and_derived_costs_separately_measured=True,
        public_seal_cost_included_in_net_comparison=True,cache_policy='fresh per-trial public append/readback; warm frozen arrays; ABBA and reverse-frame BAAB',
        performance_screen='net wall+threadCPU median improvement>=10percent on four reusable frames; fallback449 regression<=10percent',
        exit0_is_not_performance_acceptance=True,benchmark_writes_only_private_tmp=True,
        output=str(OUTPUT),only_small_result_saved_to_verified_output=True,
        physical_steps=0,qualification_passed=None,simulation_phase_success=None,full_task_success=None,
        hardware_connected=False,lift_tested=False,production_source_unchanged=True,live_source1281_unchanged=True,
        main_trial_worker=worker_ref,main_trial_review=review_ref,main_trial_phase_result=review.get('simulation_phase_success'),
        task_inactive_observation=owner,pause_binding=pause,storage_binding=binding,resources=available,helper=reference(__file__)))
    criteria=copy.deepcopy(template);criteria['plan']=plan_ref;criteria['source_manifest']=manual_ref
    criteria['sources']['candidate_stream']=staged['candidate_sensor_stream.py']
    criteria.pop('_draft_only',None)
    criterion_ref=write_new(PLAN/'runner_criteria.json',criteria)
    argv=[staged['npz_ab_runner.py']['path'],'run','--criteria',criterion_ref['path'],'--criteria-sha256',criterion_ref['sha256']]
    receipt=dict(schema=1,staged=True,runner_started=False,tests_started=False,physical_steps=0,
        source_manifest=manual_ref,base_source_manifest=base_ref,plan=plan_ref,runner_criteria=criterion_ref,
        staged_sources=staged,manual_additions=additions,existing_canonical_sources_replaced=[],
        exact_declared_append_calls=131,benchmark_not_executed=True,NPZ_bytes_read_by_staging=0,
        original_three_dependency_history_preserved=True,original_manifest1263_used_as_isolation_base=False,
        next_launch=dict(output=str(OUTPUT),manifest=manual_ref['path'],argv=argv,cpus=[8],timeout_sec=75),
        pause_after_staging=pause_gate(),helper=reference(__file__))
    need(reference(BASE)==base_ref,'original1281 manifest changed during staging')
    write_new(PLAN/'staging_receipt.json',receipt)
    (PLAN/'helper.py').write_bytes(Path(__file__).read_bytes())
    storage.validate(PLAN,expected=binding)
    print(json.dumps(receipt,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
