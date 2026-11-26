"""Read immutable historical performance records; no physics, tests or services."""
from pathlib import Path
import collections
import hashlib
import json
import os
import statistics

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT=Path(__file__).resolve().parent
P=C/'link_r1392/experiments/production_full_chain_r1394/physics'

def ref(path):
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())

def read(path):return json.loads(path.read_bytes())

def quant(values,q):
    values=sorted(values);p=(len(values)-1)*q;a=int(p)
    return values[a]+(values[min(a+1,len(values)-1)]-values[a])*(p-a)

def main():
    worker=read(P/'worker_results.json');rgbd=worker['rgbd_metrics']
    benchmark=read(C/'sensor_codec_benchmark_r1446/results.json')
    intervals=[];rows=[json.loads(line) for line in (C/'performance_r1396/samples.jsonl').read_text().splitlines()]
    hz=os.sysconf('SC_CLK_TCK')
    def indexed(row):
        return {(p['pid'],t['tid']):(p['role'],t) for p in row['processes'] for t in p['threads']}
    for a,b in zip(rows,rows[1:]):
        if not 0<a.get('physics',{}).get('real_steps',0)<b.get('physics',{}).get('real_steps',0):continue
        elapsed=(b['at_ns']-a['at_ns'])/1e9;before=indexed(a);after=indexed(b)
        roles=collections.defaultdict(lambda:dict(cpu_sec=0.,cumulative_runqueue_sec=0.))
        for key,(role,t) in after.items():
            if key not in before:continue
            old=before[key][1]
            cpu=(t['cpu_ticks']-old['cpu_ticks'])/hz
            queue=(int(t['schedstat'].split()[1])-int(old['schedstat'].split()[1]))/1e9
            if cpu<0 or queue<0:continue
            roles[role]['cpu_sec']+=cpu;roles[role]['cumulative_runqueue_sec']+=queue
        for group,names in [('world_plus_sensor',['simulation_validation.a_physics_worker','simulation_validation.sensor_process']),
                            ('graph_plus_perception',['simulation_validation.graph_process','simulation_validation.perception_process'])]:
            roles[group]={k:sum(roles[n][k] for n in names) for k in ('cpu_sec','cumulative_runqueue_sec')}
        intervals.append(dict(wall_sec=elapsed,roles=dict(roles)))
    total=sum(x['wall_sec'] for x in intervals);util={}
    for role in sorted({k for row in intervals for k in row['roles']}):
        values=[x['roles'].get(role,dict(cpu_sec=0.))['cpu_sec']/x['wall_sec'] for x in intervals]
        cpu=sum(v*x['wall_sec'] for v,x in zip(values,intervals))
        util[role]=dict(cpu_sec=cpu,mean_cores=cpu/total,
            cores_p50=quant(values,.5),cores_p90=quant(values,.9),cores_p95=quant(values,.95),cores_max=quant(values,1),
            cumulative_thread_runqueue_sec=sum(x['roles'].get(role,dict(cumulative_runqueue_sec=0.))['cumulative_runqueue_sec'] for x in intervals))
    parent=read(P/'production_graph_process/parent_results.json')['synchronous_ipc_wall']
    child=read(P/'production_graph_process/child_results.json')['operation_costs']
    ipc={}
    for op in ('next_command','commit_written','update'):
        value=parent[op];body=[v for k,v in child.items() if k.startswith(op+'/')]
        response=[v for k,v in child.items() if k.startswith(op+':response/')]
        ipc[op]=dict(calls=value['calls'],parent_total_sec=value['total_ns']/1e9,
            parent_send_sec=value['send_ns']/1e9,parent_wait_read_sec=value['response_wait_read_ns']/1e9,
            child_body_wall_sec=sum(x['wall_ns'] for x in body)/1e9,
            child_body_cpu_sec=sum(x['thread_cpu_ns'] for x in body)/1e9,
            child_response_wall_sec=sum(x['wall_ns'] for x in response)/1e9,
            child_response_cpu_sec=sum(x['thread_cpu_ns'] for x in response)/1e9)
    pairs=[]
    for item in benchmark['pairs']:
        i=item['frame_index'];b=item['baseline'];a=item['candidate']
        pair=dict(frame_index=i,baseline_append_sec=b['original_append_sec']+b['derived_append_sec'],
            candidate_append_sec=a['original_append_sec']+a['derived_append_sec'],
            wall_ratio=item['total_wall_ratio'],baseline_npz_bytes=b['total_npz_bytes'],candidate_npz_bytes=a['total_npz_bytes'])
        for mode in ('off','on'):
            run=read(C/('sensor_codec_benchmark_r1446/pair_%06d_%s/results.json'%(i,mode)))
            pair[mode]=dict(required_readbacks=run['required_readbacks'],construction_sec=run['stream_construction_sec'],
                append_cpu_sec=run['original_append_cpu_sec']+run['derived_append_cpu_sec'])
        pairs.append(pair)
    record=rgbd['sensor_stream']['record_io_sec']+rgbd['derived_sensor_stream']['record_io_sec']
    ratio=benchmark['total_median_wall_ratio'];saving=record*(1-ratio);wall=worker['physics_wall_sec']
    estimated=wall-saving
    result=dict(schema=1,read_only=True,physical_steps_started=0,tests_run=0,services_controlled=False,
        references=dict(worker=ref(P/'worker_results.json'),benchmark=ref(C/'sensor_codec_benchmark_r1446/results.json'),
            samples=ref(C/'performance_r1396/samples.jsonl'),parent_graph=ref(P/'production_graph_process/parent_results.json'),
            child_graph=ref(P/'production_graph_process/child_results.json'),helper=ref(Path(__file__))),
        codec=dict(component_improvement_fraction=1-ratio,pairs=pairs,integrity_passed=benchmark['integrity_passed'],
            frozen_disk_gate_passed=benchmark['disk_budget_passed'],median_npz_bytes_ratio=benchmark['median_npz_bytes_ratio'],
            extra_npz_decompressions_per_append=0,original_load_packet_calls_per_append=1,
            extra_archive_sha256_reads_per_append=1,
            extra_checks='exact metadata/key-order/dtype/shape/C-order bytes comparison using existing restored arrays; event after successful validation',
            extra_array_tobytes_volume_per_append_bytes=2*(653*489*5+6*8+2*16*8),
            startup_binding_once_per_stream=True),
        A1394=dict(wall_sec=wall,simulated_sec=worker['rounds'][0]['metrics']['simulated_sec'],frames=rgbd['frames'],
            measured_record_original_plus_derived_sec=record,record_fraction_of_wall=record/wall,
            measured_phase_components=worker['rounds'][0]['metrics'],
            graph_outer_sec=worker['rounds'][0]['production_graph_sec'],
            sensor={k:rgbd[k] for k in ['render_sec','encoding_sec','raw_image_io_sec','sensor_process','pipeline','remote_render']},
            ipc=ipc,
            projection=dict(kind='scenario estimate; not measured full-task speedup',
                assumption='component ratio transfers; every saved record second removes a critical-path wall second; scheduling/render/algorithm path unchanged',
                record_scaled_saving_sec=saving,full_wall_fraction_saved=saving/wall,
                projected_wall_sec=estimated,projected_rtf=worker['rounds'][0]['metrics']['simulated_sec']/estimated,
                absolute_microbenchmark_median_delta_times_frames_sec=statistics.median(x['baseline_append_sec']-x['candidate_append_sec'] for x in pairs)*rgbd['frames'],
                caveat='asynchronous capture overlaps graph/control; actual wall saving can be smaller or differ; phases are nested and must not be summed')),
        cpu_measurement=dict(intervals=len(intervals),advancing_wall_sec=total,ticks_per_sec=hz,roles=util,
            method='adjacent samples with advancing physics; positive CPU/runqueue deltas for threads alive in both endpoints; 2sec cadence',
            limitations=['short-lived/new/dead thread endpoint work omitted','only explicit Python roles sampled; native MoveIt child processes not covered',
                'runqueue is cumulative across overlapping threads, not wall-time saving','2sec rates hide millisecond bursts/GIL scheduling',
                'no per-CPU load or VMware host steal-time captured']),
        next_single_factor=dict(name='isolated role allocation: physics2, graph4, prediction2 within same eight CPU budget',
            baseline=dict(physics=[4,5,6,7],graph=[8,9],prediction=[10,11]),
            candidate=dict(physics=[4,5],graph=[6,7,8,9],prediction=[10,11]),
            rationale='world+sensor maximum observed 2sec CPU rate<1 core with little runqueue; graph/perception show much larger burst load and queue; preserve prediction reservation',
            no_speedup_claim=True,
            unchanged=['number of workers','source/header stamps','physical timestep','physics/model','all per-step checks','pre-mj_step commit acknowledgment','all three synchronous RPCs','clock/timeout policies','codec setting'],
            proposed_measurements=['compare same-A source-bound full task after preceding factor is sealed','existing HandoffCosts body/response wall and thread CPU by active_action/other','existing parent synchronous_ipc_wall send/wait/read/validate','existing 2sec sampler extended to native children and per-role actual affinity; optional bounded <=10sec high-rate windows','runqueue and CPU rates normalized by matching physical/source-time windows','full-chain checks and actual steps/commands/contacts retained; changed algorithm trajectory is reported, not treated as matched workload']))
    path=OUT/'analysis.json'
    if path.exists():raise FileExistsError(path)
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(result=str(path),codec_projected_saving_sec=saving,full_task_fraction_saved=saving/wall,cpu_intervals=len(intervals))))

if __name__=='__main__':main()
