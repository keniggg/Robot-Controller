"""Read bounded frozen results only; no services, simulation or benchmarks."""
import collections
import hashlib
import json
import os
from pathlib import Path

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')

def ref(p):
    p=Path(p);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def document(p):
    return json.loads(Path(p).read_bytes())

CASES=[('A1394','link_r1392/experiments/production_full_chain_r1394/physics',1396),
       ('B1414','link_r1412/experiments/production_withheld_r1414/physics',1416),
       ('A1348','link_r1346/experiments/gpu_render_task_r1348/physics',None),
       ('B1356','link_r1354/experiments/gpu_render_task_r1356/physics',None)]
results=[]
for label,relative,performance in CASES:
    p=C/relative;wp=p/'worker_results.json';pp=p/'production_graph_process/parent_results.json'
    cp=p/'production_graph_process/child_results.json';gp=p/'production_graph/results.json'
    w,pa,ch,g=map(document,[wp,pp,cp,gp]);r=w['rounds'][0];ipc=pa['synchronous_ipc_wall']
    row=dict(case=label,references=dict(worker=ref(wp),graph_parent=ref(pp),graph_child=ref(cp),graph=ref(gp)),
        physical_steps=w['total_physical_steps'],simulation_time_sec=r['metrics']['simulated_sec'],
        physics_wall_sec=w['physics_wall_sec'],worker_measured_components=r['metrics'],
        graph_update_outer_sec=r['production_graph_sec'],graph_child_process_cpu_sec=ch['process_cpu_sec'],
        parent_ipc={k:dict(calls=v['calls'],total_sec=v['total_ns']/1e9,
            send_sec=v.get('send_ns',0)/1e9,response_wait_read_sec=v.get('response_wait_read_ns',0)/1e9,
            response_validation_sec=v.get('response_validation_ns',0)/1e9) for k,v in ipc.items()},
        child_status_response_cpu_sec=sum(v['thread_cpu_ns'] for k,v in ch['operation_costs'].items() if k.startswith('status:response/'))/1e9,
        status_final_compact_json_bytes=len(json.dumps(g['status'],separators=(',',':')).encode()),
        graph_connections=len(g['connection_delivery']['connections']))
    without={k:v for k,v in g['status'].items() if not k.startswith('production_candidate_')}
    row['candidate_metadata_final_compact_json_delta_bytes']=row['status_final_compact_json_bytes']-len(json.dumps(without,separators=(',',':')).encode())
    row['full_status_reply_count_from_operation_contract']=ipc['status']['calls']+ipc['initialize']['calls']+ipc['close']['calls']+len(list((p/'production_graph_process').glob('error_*.json')))
    v=w['rgbd_metrics'];row['sensor']=dict(frames=v['frames'],render_sec=v['render_sec'],
        encoding_sec=v['encoding_sec'],raw_image_record_verify_sec=v['raw_image_io_sec'],
        original_stream_record_verify_sec=v['sensor_stream']['record_io_sec'],
        derived_stream_record_verify_sec=v['derived_sensor_stream']['record_io_sec'],
        physics_owner_wait_sec=v['pipeline']['owner_wait_sec'],capture_wall_total_sec=v['sensor_process']['capture_wall_total_sec'],
        actual_windows_render_sec=v['remote_render']['windows_render_sec'],actual_windows_encode_sec=v['remote_render']['windows_encode_sec'])
    if performance is not None:
        sample_path=C/f'performance_r{performance}/samples.jsonl';samples=[json.loads(s) for s in sample_path.open()]
        first={};last={};roles={};hz=os.sysconf('SC_CLK_TCK')
        for sample in samples:
            for proc in sample['processes']:
                roles[proc['pid']]=proc['role']
                for t in proc['threads']:
                    key=(proc['pid'],t['tid']);value=(t['cpu_ticks'],list(map(int,t['schedstat'].split())))
                    first.setdefault(key,value);last[key]=value
        rows=[]
        for key,value in last.items():
            rows.append(dict(pid=key[0],tid=key[1],role=roles[key[0]],cpu_sec=(value[0]-first[key][0])/hz,
                runqueue_sec=(value[1][1]-first[key][1][1])/1e9,slices=value[1][2]-first[key][1][2]))
        row['load_samples']=ref(sample_path)
        row['graph_main_thread']=[x for x in rows if x['pid']==x['tid'] and x['role']=='simulation_validation.graph_process'][0]
        row['graph_threads_seen']=sum(x['role']=='simulation_validation.graph_process' for x in rows)
        row['role_cpu_sec']={role:sum(x['cpu_sec'] for x in rows if x['role']==role) for role in sorted(set(roles.values()))}
        fault=p/'sensor_fault/events.jsonl';events=[json.loads(s) for s in fault.open()]
        row['fault_receipts']=ref(fault)
        row['unchanged_depth_receipt_count']=sum(x['changed_pixels']==0 and x['original_depth_sha256']==x['derived_depth_sha256'] for x in events)
        sample_indices=([0,449,450,451,1000,1500,2500,3077] if label=='A1394' else [0,449,450,451,1000,2027])
        row['actual_archive_identity_samples']=[]
        for n in sample_indices:
            a=p/'public_sensor_stream'/f'frame_{n:06d}'/'sensor.npz';b=p/'derived_sensor_stream'/f'frame_{n:06d}'/'sensor.npz'
            ar,br=ref(a),ref(b)
            row['actual_archive_identity_samples'].append(dict(frame_index=n,original=ar,derived=br,
                byte_identical=ar['sha256']==br['sha256'],original_bytes=a.stat().st_size,derived_bytes=b.stat().st_size))
    results.append(row)
print(json.dumps(dict(schema=1,cases=results,
    read_only=True,tests_executed=False,physics_steps_started=0,services_controlled=False,
    timings_not_additive='parent IPC includes child work/wait; sensor capture includes nested record/remote work; counters called I/O also include compression/hash/readback CPU',
    cumulative_thread_runqueue_not_wall_fraction=True,metadata_not_sent_on_each_physical_step=True,
    historical_pair_not_causal_control=True,
    next_candidate='same-capture original-to-derived NPZ hardlink after exact verified identity; unchanged logical metadata and readback, unsupported/changed frames materialize normally'),ensure_ascii=False,indent=2))
