"""Single authorized component owner: four sequential CPU0/60sec cases, no retry."""
from pathlib import Path
import json,os,sys,time
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.isolation import run_isolated
from simulation_validation.evidence import checked_path,reference,write_new
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P=C/'arrival_pure_extract_plan_r1490';O=C/'arrival_pure_extract_r1492';M=C/'source_manifest_r1491.json'
EXPECTED='f9e6e8cf443b7342eee445afe832c03ac024661f3f393efd8cbe274cb658cdd8'

def resources():
    memory=dict(line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())
    return dict(at_ns=time.time_ns(),affinity=sorted(os.sched_getaffinity(0)),mem_available_bytes=int(memory['MemAvailable'].split()[0])*1024,
        cpu_pressure=Path('/proc/pressure/cpu').read_text(),io_pressure=Path('/proc/pressure/io').read_text())

def main():
    assert reference(M)['sha256']==EXPECTED
    criteria=json.loads((P/'criteria.json').read_bytes());assert len(criteria['cases'])==criteria['maximum_cases']==4
    assert criteria['maximum_workers']==1 and criteria['automatic_retry'] is False
    driver=checked_path(criteria['driver']);start=time.monotonic();rows=[];stop=None
    write_new(P/'executor_source.json',dict(helper=reference(__file__),criteria=reference(P/'criteria.json'),
        source_manifest=reference(M),single_execution_owner=True,maximum_workers=1,automatic_retry=False))
    capture=C/'link_r1482/experiments/arrival_capture_full_r1484/physics/production_graph/perception_process/arrival_input_capture'
    seal=capture/'results.json';seal_ref=None
    if seal.exists():
        sealed=json.loads(seal.read_bytes());seal_ref=write_new(P/'observer_seal_addendum.json',dict(
            observer_results=reference(seal),selected_partial_summary_unchanged=True,
            complete=sealed.get('complete'),dropped_records=sealed.get('dropped_records'),durable_records=sealed.get('durable_records'),
            durable_bytes=sealed.get('durable_bytes'),errors=sealed.get('errors'),
            selected_freeze_pairs_can_be_component_inputs_without_whole_dataset_completion=True))
    for index,case in enumerate(criteria['cases']):
        before=resources();write_new(O/('resources_before_%02d.json'%index),before)
        if 0 not in before['affinity'] or before['mem_available_bytes']<criteria['pre_execute_memory_floor_bytes']:
            stop='resource_gate_wait_without_start';break
        plan=checked_path(case['plan']);assert case['cpus']==[0] and case['timeout_sec']==60
        isolated=run_isolated(Path(case['output']),M,[str(driver),'--plan',str(plan),'--execute'],backend='ssd',cpus=[0],timeout_sec=60)
        result_path=Path(case['output'])/'results.json';result=json.loads(result_path.read_bytes()) if result_path.exists() else None
        row=dict(name=case['name'],plan=case['plan'],isolation=reference(Path(case['output'])/'isolation_result.json'),
            isolation_passed=isolated['passed'],returncode=isolated['returncode'],wall_sec=isolated['wall_sec'],
            result=reference(result_path) if result is not None else None,component_result=result)
        rows.append(row)
        if not isolated['passed'] or not isinstance(result,dict) or result.get('original_extract_calls')!=1:
            stop='isolation_or_binding_or_component_contract_failure_no_retry';break
    complete=len(rows)==4 and all(row['isolation_passed'] for row in rows)
    baselines=[r for r in rows if r['name'].endswith('original_none')]
    baseline_reproduced=bool(len(baselines)==2 and all(r['component_result']['outcome']['original_exception']==dict(
        type='MeasuredFaceUnavailable',message=criteria['baseline_expected_original_reason']) for r in baselines))
    write_new(O/'results.json',dict(schema=1,criteria=reference(P/'criteria.json'),executor=reference(__file__),source_manifest=reference(M),
        observer_seal_addendum=seal_ref,cases=rows,executed_cases=len(rows),maximum_cases=4,maximum_workers=1,cpus=[0],timeout_sec_each=60,
        automatic_retry=False,complete_component_execution=complete,baseline_original_reason_reproduced=baseline_reproduced,
        stop_reason=stop,total_wall_sec=time.monotonic()-start,original_whole_observer_completion_claimed=False,
        production_or_active_SV_modified=False,physics_started=False,owner_or_clock_or_freeze_or_identity_or_task_acceptance_claimed=False))
    print(json.dumps(dict(output=str(O),executed_cases=len(rows),complete_component_execution=complete,baseline_reproduced=baseline_reproduced,stop_reason=stop)))

if __name__=='__main__':main()
