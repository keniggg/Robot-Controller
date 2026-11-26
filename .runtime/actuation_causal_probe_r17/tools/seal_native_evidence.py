#!/usr/bin/python3
"""Verify one complete native run and report measured resources without recombining runs."""
from pathlib import Path
import argparse,importlib.util,json,re,time
D=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11')
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/actuation_causal_repair_r17')
spec=importlib.util.spec_from_file_location('_native_original_reader',D/'reconcile_current.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True)
    p.add_argument('--launch',type=Path,required=True);a=p.parse_args()
    completion=m.read(a.launch/'completion.json');assert completion['native_returncode']==0 and completion['sampler_returncode']==0
    assert completion['result']==m.ref(a.run/'result.json')
    run,workers=m.load_run(a.run)
    assert run['passed'] and run['offline_scope_complete'] and run['complete_scope_requested']
    declared,excluded=m.N['scope']();current=m.N['source_manifest'](declared)
    assert current==run['source_sha256'] and run['test_files']==declared and run['excluded_files']==excluded
    assert len(run['expected_case_ids'])==len(set(run['expected_case_ids']))==len(run['case_results'])
    cpu=[];rss=[];timing_refs=[]
    for row in run['files']:
        resource=Path(row['output'])/'resources.txt';text=resource.read_text()
        def value(label):
            found=re.search(r'^\s*'+re.escape(label)+r':\s*([0-9.]+)\s*$',text,re.M)
            assert found,(resource,label)
            return float(found.group(1))
        cpu.append(value('User time (seconds)')+value('System time (seconds)'))
        rss.append(value('Maximum resident set size (kbytes)'))
        timing_refs.append(m.ref(resource))
    samples=[json.loads(line) for line in (a.launch/'resources/samples.jsonl').read_text().splitlines()]
    active=[r for r in samples if r.get('task_scope',{}).get('scope')=='task_window'
        and 'busy_fraction_excluding_iowait' in r.get('host',{})]
    duration=sum(r['interval_sec'] for r in active);assert duration>0
    manifest=m.read(a.run/'manifest.json');cores=len(manifest['affinity'])
    summary=dict(schema=1,run=m.ref(a.run/'result.json'),launch=m.ref(a.launch/'launch.json'),
        completion=m.ref(a.launch/'completion.json'),prelaunch_assessment=m.ref(a.launch/'prelaunch_resources.json'),
        declared_files=len(declared),worker_limit=manifest['jobs'],native_wall_sec=run['wall_sec'],
        launcher_wall_sec=(completion['finished_ns']-completion['started_ns'])/1e9,
        exact_worker_resource_files=len(cpu),worker_total_cpu_sec=sum(cpu),
        worker_average_busy_core_equivalents=sum(cpu)/run['wall_sec'],
        max_single_worker_peak_rss_GiB=max(rss)/1024**2,
        host_task_sample_seconds=duration,
        host_average_busy_core_equivalents=sum(r['host']['busy_fraction_excluding_iowait']*r['interval_sec'] for r in active)*cores/duration,
        host_iowait_fraction=sum(r['host']['iowait_fraction']*r['interval_sec'] for r in active)/duration,
        host_min_available_memory_GiB=min(r['host']['memory']['MemAvailable_bytes'] for r in active)/1024**3,
        host_scope='whole local VM during task window; not worker-attributed CPU',
        acceleration_claimed=False,resource_file_bindings=timing_refs)
    m.save(OUT/'final_resource_summary.json',summary)
    provenance=dict(schema=1,created_ns=time.time_ns(),single_frozen_native_run=True,
        no_cross_version_worker_reuse=True,native_raw_reconciliation_equal=True,
        exact_case_and_file_inventory=True,source_manifest_matches_current=True,
        run=m.ref(a.run/'result.json'),manifest=m.ref(a.run/'manifest.json'),
        reader=m.ref(D/'reconcile_current.py'),native_validator=m.ref(m.P),
        offline_boundary_attempts=[],worker_artifact_bindings=[r for w in workers for r in w[1]],
        original_failed_runs_preserved=True,physical_grasp_verified=False)
    m.save(OUT/'final_native_provenance.json',provenance)
    print(json.dumps({k:summary[k] for k in ('declared_files','native_wall_sec','worker_total_cpu_sec',
        'worker_average_busy_core_equivalents','host_average_busy_core_equivalents',
        'host_iowait_fraction','host_min_available_memory_GiB')},ensure_ascii=False))
if __name__=='__main__':main()

