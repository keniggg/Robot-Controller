"""Align closed passive process samples with source-bound task/planning events."""
from pathlib import Path
from collections import Counter
import hashlib,json,math,os,re,sys,time
W=Path(__file__).resolve().parents[2]
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
P=B/'maintenance/r27_observation_planning_20261102/planar_target_attempt_20261104_r1'
OUT=P/'closed_record_analysis_r1'
R=B/'grasp_records/20261104T023355.643112Z_4520b3677cbb4508abf5aea2bbd6ee04'
S=B/'ros_log/full_latest_r27_timing_manual_20261103_r1/planar_target_actual_resources_20261104_r1'
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
def ref(p):return dict(path=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def read(p):return json.loads(p.read_bytes())
def quantiles(values):
    values=sorted(values)
    if not values:return None
    def q(f):
        p=(len(values)-1)*f;i=int(p);return values[i]+(values[min(i+1,len(values)-1)]-values[i])*(p-i)
    return dict(count=len(values),minimum=values[0],median=q(.5),p95=q(.95),maximum=values[-1])

began=time.monotonic();audit=read(OUT/'closed_record_action_audit.json')
assert ref(OUT/'closed_record_action_audit.json')['sha256']=='92e1bb714c715666de3b302d7789d2828ed342fa61c97f9e571b4085c8229461'
manifest=read(S/'manifest.json');completion=read(S/'completion.json')
storage=select('ssd');binding=storage.validate(OUT,expected=manifest['storage_binding'])
samples_ref=ref(S/'samples.jsonl');rows=[json.loads(line) for line in (S/'samples.jsonl').read_text().splitlines()]
assert len(rows)==completion['samples']==608 and completion['stop_reason']=='stop_file'
assert all(row['index']==i and all(v['valid'] for v in row['processes'].values()) for i,row in enumerate(rows))
assert all(a['wall_ns']<b['wall_ns'] and a['monotonic_ns']<b['monotonic_ns'] for a,b in zip(rows,rows[1:]))
labels=list(rows[0]['processes']);assert len(labels)==17
auth=read(R/'authorization.json');observations=read(Path(audit['observations']['path']))
delays=read(Path(audit['sdk_recorded_delays']['path']))['topics']
minimum=int(re.search(r'MODE_ATTEMPT .* minimum_stamp_ns=([0-9]+)',(R/'runner.log').read_text())[1])
assert auth['selection']['generation']==3 and auth['manual_return_verified'] is True
assert 'CANDIDATE_COMPUTATION_START success=True' in (R/'runner.log').read_text()
assert 'NO_FRESH_MODE_PREVIEW selection_changed=False terminal=' in (R/'runner.log').read_text()
assert 'CANDIDATE_COMPUTATION_STOP success=True' in (R/'runner.log').read_text()
metrics=[]
for row in observations['selected_planning_logs']:
    prefix='remote 6D pipeline metrics: '
    if row['text'].startswith(prefix):
        value=json.loads(row['text'][len(prefix):])
        metrics.append(dict(source_header_stamp_ns=row['header']['stamp_ns'],source_bag_stamp_ns=row['bag_stamp_ns'],
            serialized_sha256=row['serialized_sha256'],metric=value))
request45=next(x for x in metrics if x['metric']['request_id']==45)
request339=next(x for x in metrics if x['metric']['request_id']==339)
remote_generation=request45['metric']['generation']
cancellations=[x for x in metrics if x['metric']['generation']==remote_generation and x['metric']['status']=='GENERATION_STALE' and x['source_header_stamp_ns']>minimum]
cancel=min(x['source_header_stamp_ns'] for x in cancellations)
assert 299 < (cancel-minimum)/1e9 < 302
assert request45['metric']['generation']==request339['metric']['generation'] and auth['finished_ns']>cancel

def summarize(name,start,end,boundary):
    pointrows=[row for row in rows if start<=row['wall_ns']<end]
    pairs=[(a,b) for a,b in zip(rows,rows[1:]) if start<=a['wall_ns'] and b['wall_ns']<=end]
    covered=sum((b['monotonic_ns']-a['monotonic_ns'])*1e-9 for a,b in pairs)
    process={};cpu=0.;hostdelta=[0]*8;aggregate_peaks=[];io_total=Counter();io_valid=0
    for label in labels:
        seconds=0.;rates=[];io=Counter();valid_io=0
        for a,b in pairs:
            old,new=a['processes'][label],b['processes'][label]
            assert (old['pid'],old['start_ticks'])==(new['pid'],new['start_ticks'])
            amount=(new['cpu_ticks']-old['cpu_ticks'])/manifest['clock_ticks_per_sec'];assert amount>=0
            seconds+=amount;dt=(new['observed_monotonic_ns']-old['observed_monotonic_ns'])*1e-9
            rates.append(amount/dt)
            if old.get('io') and new.get('io'):
                valid_io+=1
                for k in old['io'].keys() & new['io'].keys():
                    value=new['io'][k]-old['io'][k];assert value>=0;io[k]+=value
        cpu+=seconds;io_total.update(io);io_valid+=valid_io
        process[label]=dict(cpu_seconds=seconds,mean_cpu_core_equivalents=seconds/covered if covered else None,
            peak_interval_cpu_core_equivalents=max(rates) if rates else None,
            peak_rss_bytes=max((r['processes'][label]['rss_bytes'] for r in pointrows),default=None),
            io_counter_deltas=dict(io),io_complete_intervals=valid_io)
    for a,b in pairs:
        for i,(old,new) in enumerate(zip(a['host']['cpu_ticks'],b['host']['cpu_ticks'])):hostdelta[i]+=new-old
        total_cpu=sum((b['processes'][n]['cpu_ticks']-a['processes'][n]['cpu_ticks'])/manifest['clock_ticks_per_sec'] for n in labels)
        aggregate_peaks.append(total_cpu/((b['monotonic_ns']-a['monotonic_ns'])*1e-9))
    ticks=sum(hostdelta)
    telemetry={}
    for topic,items in delays.items():
        selected=[x for x in items if start<=x['stamp_ns'] and x['bag_stamp_ns']<=end]
        stamps=sorted(set(x['stamp_ns'] for x in selected))
        telemetry[topic]=dict(message_count=len(selected),unique_source_stamps=len(stamps),
            recorded_delay_sec=quantiles([x['recorded_delay_sec'] for x in selected]),
            source_gap_sec=quantiles([(b-a)*1e-9 for a,b in zip(stamps,stamps[1:])]))
    return dict(name=name,start_ns=start,end_ns=end,event_window_sec=(end-start)*1e-9,boundary_evidence=boundary,
        sampled_points=len(pointrows),fully_contained_rate_intervals=len(pairs),covered_rate_sec=covered,
        rate_coverage_start_ns=pairs[0][0]['wall_ns'] if pairs else None,rate_coverage_end_ns=pairs[-1][1]['wall_ns'] if pairs else None,
        boundary_intervals_excluded=True,aggregate_cpu_seconds=cpu,mean_17_process_cpu_core_equivalents=cpu/covered if covered else None,
        peak_interval_17_process_cpu_core_equivalents=max(aggregate_peaks) if aggregate_peaks else None,
        host_busy_fraction_excluding_iowait=(ticks-hostdelta[3]-hostdelta[4])/ticks if ticks else None,
        host_iowait_fraction=hostdelta[4]/ticks if ticks else None,
        host_mem_available_min_bytes=min((r['host']['memory']['MemAvailable_bytes'] for r in pointrows),default=None),
        peak_summed_process_rss_bytes=max((sum(v['rss_bytes'] for v in r['processes'].values()) for r in pointrows),default=None),
        host_procs_running_peak=max((r['host']['procs_running'] for r in pointrows),default=None),
        host_procs_blocked_peak=max((r['host']['procs_blocked'] for r in pointrows),default=None),
        aggregate_io_deltas=dict(io_total),io_valid_process_intervals=io_valid,
        sampler_lateness_sec=quantiles([r['schedule_lateness_sec'] for r in pointrows]),
        sampler_execution_sec=quantiles([r['sampling_sec'] for r in pointrows]),processes=process,recorded_sdk_transport=telemetry)

phases=[summarize('preflight_and_old_selection',rows[0]['wall_ns'],auth['selection']['stamp_ns'],'sampler first sample to exact generation3 selection cutoff'),
    summarize('generation3_selection_handoff',auth['selection']['stamp_ns'],minimum,'selection cutoff to runner MODE_ATTEMPT minimum_stamp_ns'),
    summarize('generation3_candidate_compute_and_wait',minimum,cancel,'runner minimum before request_plan(True) to first current inference-generation cancellation metric; request/compute/wait window, not isolated CPU execution'),
    summarize('candidate_cancellation_and_manual_return',cancel,auth['finished_ns'],'first current inference-generation cancellation to wrapper verified manual-return finish'),
    summarize('post_return_recording_tail',auth['finished_ns'],completion['completed_wall_ns'],'verified manual-return finish to passive sampler completion; excludes original attempt planning, may include user alignment and normal background work')]
request_windows=[]
for item in (request45,request339):
    m=item['metric'];start=m['snapshot_evidence']['snapshot_stamp_ns'];end=item['source_header_stamp_ns']
    request_windows.append(dict(request_id=m['request_id'],remote_inference_generation=m['generation'],status=m['status'],reported_end_to_end_ms=m['end_to_end_ms'],
        source_metrics=item,resources=summarize('request_source_to_completion_'+str(m['request_id']),start,end,
            'last source capture stamp to emitted completed metric, includes transport/queue/processing; not inferred function or queue-entry start')))
output=dict(schema=1,passed=True,created_ns=time.time_ns(),extraction_source=ref(Path(__file__)),record_audit=ref(OUT/'closed_record_action_audit.json'),
    resource_manifest=ref(S/'manifest.json'),resource_samples=samples_ref,resource_completion=ref(S/'completion.json'),
    authorization=ref(R/'authorization.json'),runner_log=ref(R/'runner.log'),observations=audit['observations'],sdk_delays=audit['sdk_recorded_delays'],
    sampler_samples=len(rows),sampler_elapsed_sec=completion['elapsed_sec'],invalid_process_labels=completion['invalid_process_labels'],
    selection_generation=3,remote_inference_generation=remote_generation,counter_namespaces_are_distinct=True,
    phases=phases,request_source_to_completion_windows=request_windows,physical_execution_windows=[],physical_execution_not_observed=True,
    limitations=['17 local bound processes only; remote host CPU, GPU, wrapper and recorder processes are not included.',
        'Summed process RSS includes shared pages; it is not unique physical memory.',
        'I/O rchar/wchar are logical bytes; read_bytes/write_bytes are per-process storage accounting, not causal queue delay.',
        'Intervals crossing phase boundaries are excluded; no interpolation or extrapolation.',
        'Only archived GraspState was the previous inactive FAILED latch; no new active task state and no arm/hand goal/result occurred.',
        'Candidate phase includes real computation, RPC waits and preview waits; it is not claimed as uninterrupted CPU computation.',
        'Archived source-to-bag delays are not sensor exposure latency or proof of a specific queue bottleneck.'],
    elapsed_sec=time.monotonic()-began)
assert ref(S/'samples.jsonl')==samples_ref
storage.validate(OUT,expected=binding)
path=OUT/'resource_phase_audit.json';raw=(json.dumps(output,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
with path.open('xb') as stream:stream.write(raw);stream.flush();os.fsync(stream.fileno())
assert path.read_bytes()==raw
print(json.dumps(dict(result=ref(path),phases=[{k:p[k] for k in ('name','event_window_sec','covered_rate_sec','mean_17_process_cpu_core_equivalents','host_busy_fraction_excluding_iowait','peak_summed_process_rss_bytes')} for p in phases]),ensure_ascii=False),flush=True)
