"""Read-only custody checks for one source-bound storage-only trial."""
import json
import math
from pathlib import Path
import statistics
import sys
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
SOURCE=C/'source_manifest_r1424.json'
BASE_SOURCE=C/'source_manifest_r1403.json'
PLAN=C/'sensor_storage_plan_r1423/criteria.json'
CHECKS=C/'sensor_storage_checks_r1425/results.json'
BENCHMARK=C/'sensor_storage_benchmark_r1426/results.json'
QROOT=C/'production_candidate_requalification_r1400'
POLICY='same_capture_npz_hardlink_v1'

def need(ok,message):
    if not ok:raise ValueError(message)

def read(ref):
    return json.loads(checked_path(ref).read_bytes())

def source_transition():
    old=read(reference(BASE_SOURCE));new=read(reference(SOURCE));plan=read(reference(PLAN))
    a=old['canonical_source_sha256'];b=new['canonical_source_sha256']
    changed={p for p in a if p in b and a[p]!=b[p]};added=set(b)-set(a)
    need(plan.get('previous_manifest')==reference(BASE_SOURCE) and plan.get('source_manifest')==reference(SOURCE),
        'storage plan source references differ')
    need(not(set(a)-set(b)) and changed==set(plan['changed_sources']) and added==set(plan['added_sources']),
        'storage exact source transition differs')
    need(old.get('production_unchanged') is True and new.get('production_unchanged') is True,
        'storage trial cannot change production source')
    allowed={str(W/'simulation_validation'/n) for n in ('sensor_stream.py','live_telemetry.py')}
    need(changed==allowed,'only the two sensor storage integration files may change')
    for p in changed:
        need(reference(PLAN.parent/'before'/Path(p).name)['sha256']==a[p],
             'storage predecessor bytes not retained exactly: '+p)
    proposed=plan.get('proposed_files',[]);extra=plan.get('additional_declared_sources',{})
    need(isinstance(proposed,list) and isinstance(extra,dict),'explicit storage source inventories required')
    targets=[item['target'] for item in proposed]
    need(len(targets)==len(set(targets)) and not(set(targets)&set(extra))
         and set(targets)|set(extra)==changed|added,'storage proposal/additional inventories differ')
    for item in proposed:
        p=item['target']
        need(item.get('previous_sha256')==a.get(p) and reference(checked_path(item['proposal']))['sha256']==b[p],
            'storage exact proposal differs: '+p)
    need(all(b.get(p)==h for p,h in extra.items()),'additional bound storage sources differ')
    ignored={'canonical_source_sha256','retained_runtime_source_bindings','sensor_stream_storage_record'}
    need({k:v for k,v in old.items() if k not in ignored}=={k:v for k,v in new.items() if k not in ignored},
        'storage source revision changed unrelated selection/metadata')
    retained=dict(old.get('retained_runtime_source_bindings',{}))
    for p in changed:
        if p in retained:retained[p]=b[p]
    actual=new.get('retained_runtime_source_bindings',{})
    need(all(actual.get(p)==h for p,h in retained.items())
         and all(p in added and b[p]==h for p,h in actual.items() if p not in retained),
        'storage retained bindings changed beyond declared sources')
    record_ref=new.get('sensor_stream_storage_record')
    need(record_ref==plan.get('stream_storage_record') and record_ref==reference(PLAN.parent/'stream_storage_record.json')
         and b.get(record_ref['path'])==record_ref['sha256'],'storage record was not exactly frozen')
    record=read(record_ref)
    need(record.get('schema')==1 and record.get('kind')=='isolated_sensor_stream_storage_record'
         and record.get('policy')==POLICY and record.get('hardware_connected') is False
         and record.get('production_files_modified') is False,'storage record scope differs')
    names={str(W/'simulation_validation'/n) for n in ('sensor_stream_storage_policy.py','sensor_stream.py','live_telemetry.py')}
    need(set(record.get('source_files',{}))==names and all(b[p]==h==reference(p)['sha256']
        for p,h in record['source_files'].items()),'storage implementation role hashes differ')
    need(record.get('storage_binding')==plan.get('storage_binding'),'storage record/plan target identity differs')
    for name in ('numpy_module','numpy_savez_source','zipfile_source'):checked_path(record['numerical_stack'][name])
    return dict(before=reference(BASE_SOURCE),after=reference(SOURCE),source_plan=reference(PLAN),
        changed=sorted(changed),added=sorted(added),removed=[],production_unchanged=True,
        verified_sources={p:reference(p) for p in changed|added},policy_record=record_ref)

def qualification_dependencies_current():
    """Keep qualification1400 under its own executed1403 source, never relabel it."""
    source=read(reference(BASE_SOURCE));active=read(reference(SOURCE))
    report_ref=reference(QROOT/'results.json');report=read(report_ref)
    qref=report['qualification'];q=read(qref);seal=read(report['accepted_qualification'])
    need(report.get('accepted') is True and report.get('source_manifest')==reference(BASE_SOURCE)
         and report.get('fresh_case_count')==7 and q.get('qualified') is True,
        'retained qualification is incomplete or relabelled')
    sources=q['binding']['sources'];need(len(sources)==47,'actual retained qualification inventory differs')
    need(all(reference(p)['sha256']==h for p,h in sources.items()),'qualification dependency bytes changed')
    for p,h in sources.items():
        if p in source['canonical_source_sha256']:
            need(active['canonical_source_sha256'].get(p)==source['canonical_source_sha256'][p]==h,
                'new source changed an actual qualified dependency: '+p)
    iso_ref=seal['isolation_result'];iso=read(iso_ref);command=read(seal['command'])
    need(iso.get('passed') is True and iso.get('returncode')==0
         and iso.get('source_manifest_sha256')==reference(BASE_SOURCE)['sha256']
         and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
         and command.get('manifest')==str(BASE_SOURCE),'retained qualification isolation provenance differs')
    audits=sorted(checked_path(iso_ref).parent.glob('imports.*.json'))
    need(audits and len(audits)==iso.get('imported_source_audits'),'qualification imported dependency audit absent')
    dependencies={}
    for path in audits:
        audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
            'qualification import audit incomplete')
        for item in audit.get('sources',[]):
            p=item['path'];h=item['sha256']
            need(h==item['expected_sha256']==reference(p)['sha256'],'qualified actual import bytes changed: '+p)
            if item.get('category')=='project':need(active['canonical_source_sha256'].get(p)==h,
                'qualified project dependency is not frozen in current source: '+p)
            dependencies[p]=h
    changed=set(source_transition()['changed'])
    need(not(changed&set(dependencies)),'storage revision touched an actual qualification import')
    return dict(review=report_ref,qualification=qref,accepted_qualification=report['accepted_qualification'],
        qualification_execution_manifest=reference(BASE_SOURCE),qualification_reexecuted=False,
        fresh_qualification_case_count=0,retained_qualification_case_count=7,
        bound_source_count=len(sources),actual_import_dependency_count=len(dependencies),
        import_audits=[reference(p) for p in audits],all_actual_dependencies_current=True)

def prerequisite_records():
    transition=source_transition();record=read(reference(SOURCE))['sensor_stream_storage_record']
    q=qualification_dependencies_current()
    checks=read(reference(CHECKS));benchmark=read(reference(BENCHMARK))
    need(checks.get('all_passed') is True and checks.get('source_manifest')==reference(SOURCE)
         and checks.get('exact_collected_test_coverage') is True
         and type(checks.get('total_cases')) is int and checks['total_cases']>0
         and checks['total_cases']==checks.get('expected_total_cases'),'new storage checks incomplete')
    criterion=read(checks['criteria'])
    need(checks['criteria']==reference(CHECKS.parent/'criteria.json')
         and checks.get('plan')==reference(PLAN) and criterion.get('plan')==reference(PLAN)
         and checks.get('stream_storage_record')==record==criterion.get('stream_storage_record'),
        'storage checks did not bind this exact plan and policy record')
    off_ref=criterion['defaultoff_manifest'];off=read(off_ref);active=read(reference(SOURCE))
    expected_off=dict(active);need(expected_off.pop('sensor_stream_storage_record')==record and off==expected_off,
        'storage default-off checks changed anything besides the one selector')
    collected=read(checks['collected']);groups=checks['groups']
    need(checks['collected']==reference(CHECKS.parent/'collected_cases.json')
         and collected.get('collection_complete') is True and len(groups)==len(collected.get('groups',[]))==7,
        'new storage checks omitted their complete seven-file collection')
    def ids(ref,expected_path):
        need(ref==reference(expected_path),'storage test inventory path/hash differs')
        value=read(ref);actual=value['collected_case_ids']
        need(value.get('exitstatus')==0 and value.get('source_manifest')==off_ref['path']
             and actual and len(actual)==len(set(actual)),
            'actual storage test collection/execution inventory is incomplete')
        return actual
    all_ids=[]
    for number,(collection,group) in enumerate(zip(collected['groups'],groups)):
        directory=CHECKS.parent/('run_%02d'%number);collection_dir=CHECKS.parent/('collect_%02d'%number)
        expected=ids(collection['inventory'],collection_dir/'test_inventory.json')
        executed=ids(group['inventory'],directory/'test_inventory.json')
        need(group.get('collected_inventory')==collection['inventory'] and expected==executed==group.get('nodeids')
             and group.get('exact_group_coverage') is True and group.get('passed') is True,
            'storage test collected/executed case IDs differ')
        for row,output in ((collection,collection_dir),(group,directory)):
            iso_ref=reference(output/'isolation_result.json');iso=read(iso_ref);command=read(reference(output/'command.json'))
            need(row.get('isolation')==iso_ref and row.get('isolation_summary')==iso and row.get('passed') is True
                 and row.get('source_manifest')==off_ref and iso.get('passed') is True and iso.get('returncode')==0
                 and iso.get('source_manifest_sha256')==off_ref['sha256'] and not iso.get('source_changed')
                 and not iso.get('import_violations') and not iso.get('boundary_attempts')
                 and iso.get('sandbox',{}).get('private_namespace_verified') is True
                 and iso.get('seccomp',{}).get('installed') is True
                 and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
                 and command.get('manifest')==off_ref['path'] and command.get('manifest_sha256')==off_ref['sha256']
                 and command.get('hardware_access') is False and command.get('production_writable') is False
                 and command.get('network_permitted') is False,'actual storage test isolation provenance differs')
            audits=sorted(output.glob('imports.*.json'))
            need(audits and len(audits)==iso['imported_source_audits'],'storage test actual source import audit absent')
            for path in audits:
                audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
                    'storage test source audit incomplete')
                for imported in audit.get('sources',[]):
                    path=imported['path'];sha=imported['sha256']
                    need(reference(path)['sha256']==sha==imported['expected_sha256'],
                        'storage test actual imported bytes changed: '+path)
                    if imported.get('category')=='project':need(off['canonical_source_sha256'].get(path)==sha,
                        'storage test source was not frozen: '+path)
        xml_ref=reference(directory/'junit.xml');need(group.get('junit')==xml_ref,'storage test JUnit reference differs')
        tree=ET.parse(checked_path(xml_ref));counts={k:sum(int(x.get(k,0)) for x in tree.iter('testsuite'))
            for k in ('tests','failures','errors','skipped')}
        actual_junit=[x.get('classname','')+'::'+x.get('name','') for x in tree.iter('testcase')]
        def key(node):
            parts=node.split('::');return parts[0][:-3].replace('/','.')+''.join('.'+x for x in parts[1:-1])+'::'+parts[-1]
        expected_junit=[key(node) for node in expected]
        need(counts==dict(tests=len(expected),failures=0,errors=0,skipped=0)==group.get('junit_counts')
             and sorted(actual_junit)==sorted(expected_junit)==sorted(group.get('actual_junit_ids',[])),
            'actual storage test JUnit cases failed or coverage differs')
        all_ids.extend(expected)
    need(len(all_ids)==len(set(all_ids))==checks['total_cases']==collected.get('total_cases'),
        'storage checks have omitted or duplicate case execution')
    need(benchmark.get('integrity_passed') is True and benchmark.get('source_manifest')==reference(SOURCE)
         and benchmark.get('bytes_identical') is True and isinstance(benchmark.get('pairs'),list)
         and benchmark['pairs'],'paired frozen-input storage benchmark incomplete')
    benchmark_proof=benchmark_evidence(benchmark)
    need(benchmark.get('all_passed') is True and benchmark_proof['performance_improvement_passed'],
        'predeclared storage improvement rejected: derived median ratio=%s, combined median ratio=%s; each must be <=0.90' %
        (benchmark_proof['eligible_median_wall_ratio'],benchmark_proof['eligible_median_total_wall_ratio']))
    return dict(storage_source_plan=reference(PLAN),sensor_stream_storage_record=record,
        storage_checks=reference(CHECKS),storage_benchmark=reference(BENCHMARK),
        storage_benchmark_evidence=benchmark_proof,retained_qualification=q,source_transition=transition)

def benchmark_evidence(summary):
    """Recompute the frozen component gate from each actual isolated result."""
    root=BENCHMARK.parent;criterion_ref=summary['criteria']
    need(criterion_ref==reference(root/'criteria.json'),'benchmark criteria path/hash differs')
    criterion=read(criterion_ref);inputs=criterion['inputs'];pairs=summary['pairs']
    need(criterion.get('source_manifest')==reference(SOURCE)
         and criterion.get('improvement_statistic')=='median_of_eligible_pair_wall_ratios'
         and criterion.get('eligible_median_ratio_max')==.90
         and criterion.get('total_improvement_statistic')=='median_of_eligible_pair_total_record_wall_ratios'
         and criterion.get('eligible_median_total_ratio_max')==.90,
        'benchmark changed its predeclared component statistic or improvement threshold')
    off_ref=criterion['defaultoff_manifest'];off=read(off_ref);active=read(reference(SOURCE))
    expected_off=dict(active);expected_off.pop('sensor_stream_storage_record')
    need(off==expected_off,'benchmark baseline manifest changed anything besides policy selection')
    need(len(inputs)==len(pairs)==8 and len({x['frame_index'] for x in inputs})==8
         and len({x['frame_index'] for x in pairs})==8,'benchmark fixed pair coverage differs')
    by_index={x['frame_index']:x for x in pairs};ratios=[];total_ratios=[];verified=[]
    for sample in inputs:
        index=sample['frame_index'];pair=by_index[index];sides={}
        eligible=sample['expected_eligible']
        need(type(eligible) is bool and eligible==(sample['original_archive']['sha256']==sample['derived_archive']['sha256']),
            'frozen benchmark eligibility differs from actual immutable NPZ equality')
        for name,mode,manifest_ref in [('baseline','off',off_ref),('candidate','on',reference(SOURCE))]:
            side=pair[name];result_ref=side['result'];result_path=checked_path(result_ref)
            need(root in result_path.parents and result_path.name=='results.json','benchmark result escapes declared output')
            output=result_path.parent;result=read(result_ref);iso_ref=side['isolation'];iso=read(iso_ref)
            command=read(reference(output/'command.json'))
            need(iso_ref==reference(output/'isolation_result.json') and side.get('isolation_summary')==iso
                 and iso.get('passed') is True and iso.get('returncode')==0
                 and iso.get('source_manifest_sha256')==manifest_ref['sha256'] and not iso.get('source_changed')
                 and not iso.get('import_violations') and not iso.get('boundary_attempts')
                 and iso.get('sandbox',{}).get('private_namespace_verified') is True
                 and iso.get('seccomp',{}).get('installed') is True
                 and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
                 and command.get('manifest')==manifest_ref['path']
                 and command.get('manifest_sha256')==manifest_ref['sha256']
                 and command.get('hardware_access') is False and command.get('production_writable') is False
                 and command.get('network_permitted') is False,'benchmark actual isolation/command failed')
            audits=sorted(output.glob('imports.*.json'))
            need(audits and len(audits)==iso.get('imported_source_audits'),'benchmark source audit absent')
            for path in audits:
                audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
                    'benchmark actual source import audit incomplete')
                for imported in audit.get('sources',[]):
                    path=imported['path'];sha=imported['sha256']
                    need(sha==imported['expected_sha256']==reference(path)['sha256'],
                        'benchmark actual imported bytes changed: '+path)
                    if imported.get('category')=='project':need(active['canonical_source_sha256'].get(path)==sha,
                        'benchmark actual project dependency was not frozen: '+path)
            expected_reuse=int(mode=='on' and eligible)
            need(result.get('schema')==1 and result.get('mode')==mode and result.get('frame_index')==index
                 and result.get('source_manifest')==manifest_ref and result.get('integrity_passed') is True
                 and result.get('bytes_identical') is True and result.get('required_readbacks')==2
                 and result.get('reused')==expected_reuse and result.get('same_inode') is bool(expected_reuse)
                 and result.get('physical_steps')==0 and result.get('hardware_connected') is False
                 and result.get('source_stamps_changed') is False,'benchmark packet/readback/reuse result failed')
            for target,input_key in [('original_archive','original_archive'),('archive','derived_archive'),
                                     ('original_metadata','original_metadata'),('metadata','derived_metadata')]:
                actual=result[target];expected=sample[input_key]
                need(root in checked_path(actual).parents and actual['sha256']==expected['sha256'],
                    'benchmark actual output bytes differ from frozen input: '+target)
            elapsed=result['derived_append_sec'];original_elapsed=result['original_append_sec']
            need(all(type(x) in (int,float) and math.isfinite(x) and x>0 for x in (elapsed,original_elapsed)),
                'benchmark measured component wall duration is invalid')
            sides[name]=dict(result=result_ref,isolation=iso_ref,derived_append_sec=elapsed,
                original_append_sec=original_elapsed,total_record_sec=elapsed+original_elapsed,
                actual_import_audits=[reference(p) for p in audits],required_readbacks=2,expected_reuse=expected_reuse)
        ratio=sides['candidate']['derived_append_sec']/sides['baseline']['derived_append_sec']
        total_ratio=sides['candidate']['total_record_sec']/sides['baseline']['total_record_sec']
        need(pair.get('passed') is True and pair.get('bytes_identical') is True
             and abs(pair.get('wall_ratio',math.inf)-ratio)<=1e-12
             and abs(pair.get('total_wall_ratio',math.inf)-total_ratio)<=1e-12,
            'reported per-pair measured derived/total duration ratios differ')
        if eligible:ratios.append(ratio);total_ratios.append(total_ratio)
        verified.append(dict(frame_index=index,eligible=eligible,wall_ratio=ratio,total_wall_ratio=total_ratio,**sides))
    need(len(ratios)==6,'benchmark eligible/changed-prefix pair coverage differs')
    median=statistics.median(ratios);total_median=statistics.median(total_ratios)
    reported=summary.get('eligible_pair_wall_ratios')
    need(isinstance(reported,list) and len(reported)==len(ratios)
         and all(type(x) in (int,float) and math.isfinite(x) for x in reported)
         and all(abs(a-b)<=1e-12 for a,b in zip(sorted(reported),sorted(ratios)))
         and abs(summary.get('eligible_median_wall_ratio',math.inf)-median)<=1e-12,
        'benchmark predeclared median-of-pair-ratios statistic does not recompute')
    reported_total=summary.get('eligible_pair_total_wall_ratios')
    need(isinstance(reported_total,list) and len(reported_total)==len(total_ratios)
         and all(type(x) in (int,float) and math.isfinite(x) for x in reported_total)
         and all(abs(a-b)<=1e-12 for a,b in zip(sorted(reported_total),sorted(total_ratios)))
         and abs(summary.get('eligible_median_total_wall_ratio',math.inf)-total_median)<=1e-12
         and summary.get('eligible_median_ratio_max')==.90
         and summary.get('eligible_median_total_ratio_max')==.90,
        'benchmark combined original+derived record statistic does not recompute')
    passed=median<=.90 and total_median<=.90
    need(summary.get('performance_improvement_passed') is passed and summary.get('all_passed') is passed,
        'benchmark overall outcome differs from its frozen two improvement predicates')
    return dict(criteria=criterion_ref,verified_pairs=verified,eligible_pair_wall_ratios=ratios,
        eligible_median_wall_ratio=median,eligible_median_ratio_max=.90,
        eligible_pair_total_wall_ratios=total_ratios,eligible_median_total_wall_ratio=total_median,
        eligible_median_total_ratio_max=.90,
        improvement_statistic='median_of_eligible_pair_wall_ratios',
        total_improvement_statistic='median_of_eligible_pair_total_record_wall_ratios',
        integrity_verified=True,performance_improvement_passed=passed,
        derived_improvement_passed=median<=.90,combined_improvement_passed=total_median<=.90,
        immutable_bytes_and_readbacks_preserved=True,full_loop_speedup_inferred=False)

def actual_storage_evidence(physics,worker):
    """Recompute complete runtime ledgers, bytes and same-capture link identities."""
    physics=Path(physics);prerequisites=prerequisite_records();record=prerequisites['sensor_stream_storage_record']
    final=worker['rgbd_final_metrics'];count=final['frames'];need(type(count) is int and count>450,
        'actual storage trial lacks the frozen fault prefix and recovered suffix')
    child=read(reference(physics/'sensor_process/child_results.json'))
    need(child.get('frames')==count and child.get('failure') is None and child.get('finalization_failure') is None,
        'storage child did not seal actual capture count')
    need(child.get('physical_steps')==0 and child.get('blocked_step_attempts')==0,
        'sensor storage evidence cannot own physics')
    fault_path=physics/'sensor_fault/events.jsonl';fault=[json.loads(x) for x in fault_path.read_bytes().splitlines() if x]
    need(len(fault)==count,'actual fault ledger count differs from capture count')
    streams={};total_reused=0;total_reused_bytes=0
    for stream,metric in [('public_sensor_stream','sensor_stream'),('derived_sensor_stream','derived_sensor_stream')]:
        root=physics/stream;metrics=final[metric];cmetrics=child['final_metrics'][metric]
        need(metrics==cmetrics and metrics.get('frames')==count and metrics.get('rejected_frames')==0,
            'final owner and sensor stream metrics differ')
        index_ref=metrics['index'];need(index_ref==reference(root/'frames.jsonl'),'stream index path/hash differs')
        rows=[json.loads(x) for x in checked_path(index_ref).read_bytes().splitlines() if x]
        storage=metrics.get('storage_policy')
        need(isinstance(storage,dict) and storage.get('policy_record')==record and storage.get('implementation')==POLICY
             and storage.get('required_packet_readback_preserved') is True
             and storage.get('sensor_or_clock_modified') is False,'actual storage policy missing or changed')
        event_ref=storage['events'];need(event_ref==reference(root/'storage_reuse.jsonl'),'reuse ledger path/hash differs')
        events=[json.loads(x) for x in checked_path(event_ref).read_bytes().splitlines() if x]
        need(len(rows)==len(events)==count,'reuse ledger must cover every admitted frame exactly once')
        materialized=reused=reused_bytes=0;reasons={};packets=[]
        for i,(row,event) in enumerate(zip(rows,events)):
            packet=root/('frame_%06d'%i);metadata_ref=reference(packet/'sensor.json');metadata=read(metadata_ref)
            archive_ref=reference(packet/'sensor.npz');stat=(packet/'sensor.npz').stat()
            need(row.get('frame_index')==i and row.get('cycle')==0 and row.get('rejection') is None
                 and row.get('packet')==metadata_ref and row.get('simulation_time_sec')==metadata['simulation_time_sec'],
                'actual sensor stream ordering/metadata differs')
            need(event.get('schema')==1 and event.get('frame_index')==i
                 and event.get('simulation_time_sec')==metadata['simulation_time_sec']
                 and event.get('policy_record')==record and event.get('metadata')==metadata_ref
                 and event.get('archive')==archive_ref and metadata['arrays_sha256']==archive_ref['sha256']
                 and event.get('required_packet_readback_completed') is True
                 and event.get('source_stamps_changed') is False and event.get('sensor_bytes_changed') is False
                 and event.get('physical_steps')==0,'actual reuse receipt identity/readback differs')
            mode=event.get('mode');reason=event.get('reason')
            need(isinstance(reason,str) and reason,'explicit materialization/reuse reason required')
            if mode=='same_capture_hardlink':
                need(stream=='derived_sensor_stream' and reason=='exact_same_capture',
                    'only same-capture derived stream may reuse original evidence')
                original=physics/'public_sensor_stream'/packet.name/'sensor.npz';original_ref=reference(original)
                before=original.stat()
                need(event.get('original_archive')==original_ref and original_ref['sha256']==archive_ref['sha256']
                     and (before.st_dev,before.st_ino)==(stat.st_dev,stat.st_ino)
                     and before.st_nlink==stat.st_nlink==2,'actual reused NPZ is not the exact original hardlink')
                need(fault[i].get('changed_pixels')==0,'changed fault pixels were aliased to original bytes')
                reused+=1;reused_bytes+=stat.st_size
            else:
                need(mode=='materialized' and event.get('original_archive') is None,
                    'unknown storage mode or fabricated original reference')
                materialized+=1;reasons[reason]=reasons.get(reason,0)+1
            packets.append(dict(metadata=metadata,archive=archive_ref,stat=(stat.st_dev,stat.st_ino)))
        need(storage.get('materialized')==materialized and storage.get('reused')==reused
             and storage.get('reused_bytes')==reused_bytes and storage.get('fallback_reasons')==reasons,
            'runtime storage counters do not recompute from every receipt')
        need(type(storage.get('completed_originals')) is int and 0<=storage['completed_originals']<=materialized,
            'completed-original counter is invalid')
        if stream=='public_sensor_stream':need(reused==0 and storage['completed_originals']>0,
            'original stream was not independently materialized/read back before reuse')
        else:need(storage['completed_originals']==0,'derived stream minted original-source authority')
        streams[stream]=dict(index=index_ref,events=event_ref,frames=count,materialized=materialized,
            reused=reused,reused_bytes=reused_bytes,packets=packets)
        total_reused+=reused;total_reused_bytes+=reused_bytes
    changed_prefix=0
    for i,(original,derived) in enumerate(zip(streams['public_sensor_stream']['packets'],streams['derived_sensor_stream']['packets'])):
        omit=lambda x:{k:v for k,v in x.items() if k!='arrays_sha256'}
        need(omit(original['metadata'])==omit(derived['metadata']),'storage optimization changed sensor metadata/time')
        if fault[i].get('changed_pixels',0)>0:
            need(i<450 and original['archive']['sha256']!=derived['archive']['sha256']
                 and original['stat']!=derived['stat'],'actual changed prefix did not preserve distinct sensor evidence')
            changed_prefix+=1
        elif i>=450:
            need(original['archive']['sha256']==derived['archive']['sha256'],
                'recovered suffix archive bytes differ from original')
    need(changed_prefix>0 and total_reused>0,'storage policy did not exercise both changed and reusable captures')
    # The complete destination load_packet call is already mandatory in the exact
    # hash-bound runtime source; every actual receipt above accounts for it.
    # Re-running pixel decompression is unnecessary for the immutable hardlink
    # identity proof and is not presented as a new online validation.
    for value in streams.values():value.pop('packets')
    return dict(prerequisites=prerequisites,actual_streams=streams,total_captures=count,
        changed_prefix_frames=changed_prefix,reused_archives=total_reused,reused_bytes=total_reused_bytes,
        original_destination_packet_readback_preserved=True,all_actual_ledger_rows_verified=True,
        every_archive_sha256_recomputed=True,source_header_and_clock_unchanged=True,
        sensor_or_algorithm_inputs_changed=False,physical_step_checks_unchanged=True,
        full_task_pass_from_storage_only=False,real_time_performance_accepted=False)
