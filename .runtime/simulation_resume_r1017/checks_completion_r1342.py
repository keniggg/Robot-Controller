"""Eight affected groups for completion source polling plus the retained closure chain.

Explicit run freezes a new manifest and executes tests, never a physical task.
This does not repeat or relabel the historical 523-case regression.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path, reference, write_new

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
OUT = C/'completion_source_poll_checks_r1342'
MANIFEST = C/'source_manifest_r1341.json'
GROUPS = [
 ['test_completion_source_poll.py','test_closure_endpoint_handoff.py','test_task_state_schedule.py','test_closure_finger_tracking.py'],
 ['test_closure_finger_hard_guards.py'],
 ['test_closure_phase.py','test_closure_world_evidence.py'],
 ['test_closure_phase_adapter.py','test_closure_only_diagnostic.py'],
 ['test_runtime_finalization_wiring.py','test_worker_finalization.py'],
 ['test_source_motion_budget.py','test_task_clock.py'],
 ['test_arm_write_barrier_wiring.py','test_quiesce_idle_drain_wiring.py'],
 ['test_closure_horizon.py','test_closure_contact_reference.py','test_finalization_watchdog.py']]
FILES = [name for group in GROUPS for name in group]
CHANGED = {'a_physics_worker.py','a_physics_run.py','production_sensor_graph.py'}
ADDED = {'completion_source_poll.py','test_completion_source_poll.py'}


def require(value, reason):
    if not value:
        raise ValueError(reason)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('describe','run'),nargs='?',default='describe')
    parser.add_argument('--jobs',type=int,default=8)
    args=parser.parse_args()
    require(1 <= args.jobs <= 8,'one to eight workers permitted')
    if args.operation=='describe':
        print(json.dumps(dict(output=str(OUT),manifest=str(MANIFEST),groups=GROUPS,
            requested_workers=args.jobs,maximum_actual_workers=len(GROUPS),
            reason='focused closure/physical guard and source/wiring groups; preserve four control CPUs',
            physical_task_entries=0,tests_started=False),ensure_ascii=False,indent=2))
        return 0
    from simulation_validation.batch import resources
    from simulation_validation.freeze import freeze
    from simulation_validation.isolation import _storage, run_isolated
    plan_ref=reference(C/'completion_source_poll_plan_r1340/criteria.json')
    plan=json.loads(checked_path(plan_ref).read_bytes())
    require(plan['maximum_complete_task_entries']==3 and plan['production_source_read_only'],
            'frozen independent dynamic-closing policy required')
    require(json.loads((C/'finger_response_r1261/results.json').read_bytes())['baseline_reproduced'],
            'actual short recorded-state reproduction required')
    old_ref=reference(C/'source_manifest_r1281.json')
    old=json.loads(checked_path(old_ref).read_bytes())
    frozen=freeze(checked_path(old['production_audit']))
    retained={p:h for p,h in old['canonical_source_sha256'].items()
              if p not in frozen['canonical_source_sha256']}
    for p,h in retained.items(): require(reference(p)['sha256']==h,'retained runtime source changed: '+p)
    frozen['canonical_source_sha256'].update(retained)
    frozen['retained_runtime_source_bindings']=retained
    added=set(frozen['canonical_source_sha256'])-set(old['canonical_source_sha256'])
    require(set(old['canonical_source_sha256']) <= set(frozen['canonical_source_sha256']) and added=={str(W/'simulation_validation'/n) for n in ADDED}, 'unexpected executable/source inventory change')
    delta=[path for path,sha in old['canonical_source_sha256'].items()
           if frozen['canonical_source_sha256'][path]!=sha]
    require(set(delta)=={str(W/'simulation_validation'/name) for name in CHANGED},
            'source changes differ from the reviewed endpoint terminal handshake: '+repr(delta))
    before=resources(); available=before['affinity'][4:]
    require(available and before['memory']['MemAvailable']>4*1024**3,
            'reserve first four CPUs and at least 4GiB memory for targeted isolation')
    require(before['cpu_quota_us'] in (None,'-1'),'finite CPU quota needs a separate resource budget')
    memory_jobs=max(1,int((before['memory']['MemAvailable']-3*1024**3)//(700*1024**2)))
    jobs=min(args.jobs,8,len(GROUPS),len(available),memory_jobs)
    cpus=available[:jobs]
    require(not OUT.exists() and not MANIFEST.exists(),'new single-use outputs required; no retry')
    storage,binding=_storage(OUT,'ssd'); OUT.mkdir()
    manifest_ref=write_new(MANIFEST,frozen)
    collect_out=OUT/'collection'
    collector=("import os,sys,json;os.environ['MUJOCO_GL']='disable';"
        "sys.path.insert(0,'.runtime/mujoco-3.2.3');sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');"
        "import pytest;from pathlib import Path;from _pytest.junitxml import mangle_test_address,bin_xml_escape\n"
        "class Capture:\n def pytest_collection_finish(self,session):\n"
        "  ids=[i.nodeid for i in session.items]\n"
        "  Path("+repr(str(collect_out/'nodeids.json'))+").write_text(json.dumps(ids))\n"
        "  junit_ids={}\n  for nodeid in ids:\n"
        "   names=mangle_test_address(nodeid)\n"
        "   junit_ids[nodeid]='.'.join(names[:-1])+'::'+bin_xml_escape(names[-1]).uniobj\n"
        "  Path("+repr(str(collect_out/'junit_ids.json'))+").write_text(json.dumps(junit_ids))\n"
        "raise SystemExit(pytest.main("+repr(['--collect-only','-q','-p','no:cacheprovider',
        '--basetemp='+str(collect_out/'testdata')]+['simulation_validation/'+name for name in FILES])+",plugins=[Capture()]))")
    collect_iso=run_isolated(collect_out,MANIFEST,['-c',collector],cpus=[cpus[0]],timeout_sec=60)
    require(collect_iso['passed'],'isolated test collection failed')
    ids=json.loads((collect_out/'nodeids.json').read_bytes())
    require(ids and len(ids)==len(set(ids)),'empty/duplicate collected nodeids')
    junit_ids=json.loads((collect_out/'junit_ids.json').read_bytes())
    require(set(junit_ids)==set(ids) and len(set(junit_ids.values()))==len(ids),
            'collected nodeids do not have unique exact JUnit identities')
    groups=[[x for x in ids if any(x.startswith('simulation_validation/'+name+'::')
              for name in files)] for files in GROUPS]
    require(all(groups) and sorted(x for g in groups for x in g)==sorted(ids),'group coverage differs')
    retained_criteria=json.loads((C/'endpoint_exit_checks_r1282/criteria.json').read_bytes())
    retained_ids=json.loads(checked_path(retained_criteria['collected_nodeids']).read_bytes())
    require(len(retained_ids)==523 and set(retained_ids)<set(ids),'retain all523 previous node IDs plus only new callback tests')
    require(all(n.split('::')[0]=='simulation_validation/test_completion_source_poll.py' for n in set(ids)-set(retained_ids)),'unexpected extra test source')
    write_new(OUT/'criteria.json',dict(schema=1,plan=plan_ref,previous_failed_graph_exit=reference(C/'runtime_review_r1335/results.json'),previous_manifest=old_ref,
        collection_isolation=collect_iso,collected_nodeids=reference(collect_out/'nodeids.json'),
        collected_junit_ids=reference(collect_out/'junit_ids.json'),
        source_manifest=manifest_ref,changed_sources=delta,added_sources=sorted(added),groups=groups,
        requested_workers=args.jobs,workers=jobs,cpus=cpus,resources=before,
        worker_limit_reason='min of requested<=8, eight independent groups, reserved CPUs and memory',
        full_historical_regression_repeated=False,physical_task_entries=0,
        automatic_retry=False,storage_binding=binding,helper=reference(__file__)))
    (OUT/'helper.py').write_bytes(Path(__file__).read_bytes())
    def run_group(index):
        directory=OUT/('group_%d'%index)
        pytest_args=['-q','-p','no:cacheprovider','--junitxml='+str(directory/'junit.xml'),
            '--basetemp='+str(directory/'testdata')]+groups[index]
        code=("import os,sys;os.environ['MUJOCO_GL']='disable';"
              "os.environ['SIMULATION_CLOCK_PARAMETERS']="+repr(json.dumps(dict(path=str(Path('/tmp/simulation_current_campaign_path').read_text().strip())+'/simulation_speed_parameters_r1192/derived_parameters.json',sha256=__import__('hashlib').sha256((Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())/'simulation_speed_parameters_r1192/derived_parameters.json').read_bytes()).hexdigest())))+";"
              "sys.path.insert(0,'.runtime/mujoco-3.2.3');"
              "sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');"
              'import pytest;raise SystemExit(pytest.main('+repr(pytest_args)+'))')
        iso=None
        try:
            iso=run_isolated(directory,MANIFEST,['-c',code],cpus=[cpus[index%jobs]],timeout_sec=360)
            cases=list(ET.parse(directory/'junit.xml').getroot().iter('testcase'))
            bad=[case.attrib for case in cases if any(x.tag in ('error','failure','skipped') for x in case)]
            expected=[junit_ids[nodeid] for nodeid in groups[index]]
            observed=[case.get('classname','')+'::'+case.get('name','') for case in cases]
            coverage=sorted(observed)==sorted(expected) and len(observed)==len(set(observed))
            row=dict(group=index,nodeids=groups[index],isolation=iso,collected=len(cases),
                unexpected=bad,passed=bool(iso['passed'] and cases and not bad and coverage),
                expected_test_ids=expected,test_ids=observed,exact_group_coverage=coverage,
                missing_test_ids=sorted(set(expected)-set(observed)),
                unexpected_test_ids=sorted(set(observed)-set(expected)),
                junit=reference(directory/'junit.xml'))
        except Exception as exc:
            row=dict(group=index,nodeids=groups[index],passed=False,collected=0,test_ids=[],
                expected_test_ids=[junit_ids[nodeid] for nodeid in groups[index]],
                exact_group_coverage=False,isolation=iso,error=repr(exc))
        print(json.dumps(dict(group=index,passed=row['passed'],collected=row['collected'])),flush=True)
        return row
    began=time.monotonic()
    # At most one group per CPU in each wave, including explicitly reduced jobs.
    rows=[]
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        for first in range(0,len(GROUPS),jobs):
            rows.extend(pool.map(run_group,range(first,min(first+jobs,len(GROUPS)))))
    rows.sort(key=lambda row:row['group'])
    observed_ids=[test_id for row in rows for test_id in row['test_ids']]
    exact=([row['group'] for row in rows]==list(range(len(GROUPS)))
        and len(observed_ids)==len(set(observed_ids))
        and sorted(observed_ids)==sorted(junit_ids.values())
        and all(row['exact_group_coverage'] for row in rows))
    result=dict(all_passed=bool(exact and all(row['passed'] for row in rows)),rows=rows,
        source_manifest=manifest_ref,plan=plan_ref,changed_sources=delta,added_sources=sorted(added),
        expected_total_cases=len(ids),total_cases=len(observed_ids),
        exact_test_ids_no_duplicates=exact,exact_collected_test_coverage=exact,
        wall_sec=time.monotonic()-began,resources_after=resources(),physical_task_entries=0,
        full_historical_regression_repeated=False,simulation_phase_success=False,lift_tested=False)
    write_new(OUT/'results.json',result);storage.validate(OUT,expected=binding)
    print(json.dumps(dict(all_passed=result['all_passed'],total_cases=len(observed_ids),wall_sec=result['wall_sec'])),flush=True)
    return 0 if result['all_passed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
