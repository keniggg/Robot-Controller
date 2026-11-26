"""Finite actual-packet comparison, preserving both changed-prefix controls."""
import concurrent.futures,copy,json,statistics,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'sensor_codec_benchmark_r1446'
manifest=C/'source_manifest_r1444.json';plan=C/'sensor_codec_plan_r1443/criteria.json'
checks=C/'sensor_codec_checks_r1445/results.json'
assert not out.exists();control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume']==reference(C/'resume_r1422/authorization.json')
m=json.loads(manifest.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
check=json.loads(checks.read_bytes());assert check['all_passed'] and check['source_manifest']==reference(manifest)
frozen=json.loads(plan.read_bytes());indices=[0,449,450,451,1000,1500,2500,3077]
assert indices==frozen['frozen_benchmark_frames'] and frozen['total_wall_median_ratio_max']==.90 and frozen['npz_bytes_median_ratio_max']==1.50
source=C/'link_r1392/experiments/production_full_chain_r1394/physics'
inputs=[]
for i in indices:
    orig=source/f'public_sensor_stream/frame_{i:06d}';derived=source/f'derived_sensor_stream/frame_{i:06d}'
    a=json.loads((orig/'sensor.json').read_bytes());b=json.loads((derived/'sensor.json').read_bytes())
    ar=reference(orig/'sensor.npz');br=reference(derived/'sensor.npz')
    assert a['arrays_sha256']==ar['sha256'] and b['arrays_sha256']==br['sha256']
    same=ar['sha256']==br['sha256'];assert same==(i>=450)
    inputs.append(dict(frame_index=i,original_metadata=reference(orig/'sensor.json'),original_archive=ar,
        derived_metadata=reference(derived/'sensor.json'),derived_archive=br,expected_eligible=same))
resource=resources();assert resource['memory']['MemAvailable']>6*1024**3 and set(range(4,12))<=set(resource['affinity'])
storage,binding=_storage(out,'ssd');out.mkdir();off=copy.deepcopy(m);off.pop('sensor_stream_codec_record')
write_new(out/'defaultoff_source_manifest.json',off);off_path=out/'defaultoff_source_manifest.json'
write_new(out/'criteria.json',dict(schema=1,user_resume=control['resume'],source_manifest=reference(manifest),
    defaultoff_manifest=reference(off_path),plan=reference(plan),checks=reference(checks),
    inputs=inputs,maximum_pairs=8,variants_per_pair=2,maximum_workers=8,cpus=list(range(4,12)),
    each_variant_owns_real_isolated_output=True,variants_sequential_within_pair=True,
    variant_order=['off_on' if i%2==0 else 'on_off' for i in range(8)],
    improvement_statistic='median_of_all_pair_total_record_wall_ratios',total_wall_median_ratio_max=.90,
    disk_statistic='median_of_all_pair_total_npz_byte_ratios',npz_bytes_median_ratio_max=1.50,
    original_append_setup_excluded_from_derived_timing=True,unchanged_destination_load_packet_included=True,
    fixed_packet_benchmark_only=True,physical_steps=0,hardware_connected=False,
    resources=resource,storage_binding=binding,helper=reference(__file__),runner=reference(B/'run_sensor_codec_bench_r1446.py')))
criteria=out/'criteria.json';began=time.monotonic()
def one(index):
    sample=inputs[index];number=sample['frame_index'];pair=dict(frame_index=number,eligible=sample['expected_eligible'],passed=False)
    modes=['off','on'] if index%2==0 else ['on','off']
    for mode in modes:
        target=out/f'pair_{number:06d}_{mode}';active=manifest if mode=='on' else off_path
        row=dict(source_manifest=reference(active),output=str(target),passed=False)
        try:
            iso=run_isolated(target,active,[str(B/'run_sensor_codec_bench_r1446.py'),
                '--criteria',str(criteria),'--sample-index',str(number),'--mode',mode],cpus=[4+index],timeout_sec=120.)
            r=target/'results.json';value=json.loads(r.read_bytes()) if r.exists() else {}
            row.update(result=reference(r) if r.exists() else None,isolation=reference(target/'isolation_result.json'),
                isolation_summary=iso,passed=bool(iso['passed'] and value.get('integrity_passed') is True
                    and value.get('sensor_payload_bytes_identical') is True and value.get('source_metadata_unchanged_except_archive_sha') is True and value.get('required_readbacks')==2
                    and value.get('mode')==mode and value.get('frame_index')==number),
                derived_append_sec=value.get('derived_append_sec'),original_append_sec=value.get('original_append_sec'),total_npz_bytes=value.get('total_npz_bytes'),
                sensor_payload_bytes_identical=value.get('sensor_payload_bytes_identical',False),
                source_metadata_unchanged_except_archive_sha=value.get('source_metadata_unchanged_except_archive_sha',False),
                container_bytes_identical=value.get('container_bytes_identical',False))
        except BaseException as e:row['error']=dict(type=type(e).__name__,message=str(e))
        pair['candidate' if mode=='on' else 'baseline']=row
    pair['passed']=bool(pair['candidate']['passed'] and pair['baseline']['passed'])
    pair['sensor_payload_bytes_identical']=bool(pair['candidate'].get('sensor_payload_bytes_identical') and pair['baseline'].get('sensor_payload_bytes_identical'))
    pair['source_metadata_unchanged_except_archive_sha']=bool(pair['candidate'].get('source_metadata_unchanged_except_archive_sha') and pair['baseline'].get('source_metadata_unchanged_except_archive_sha'))
    if pair['passed']:
        pair['wall_ratio']=pair['candidate']['derived_append_sec']/pair['baseline']['derived_append_sec']
        pair['total_wall_ratio']=(pair['candidate']['original_append_sec']+pair['candidate']['derived_append_sec'])/(pair['baseline']['original_append_sec']+pair['baseline']['derived_append_sec'])
    return pair
with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:pairs=list(pool.map(one,range(len(inputs))))
integrity=all(p['passed'] for p in pairs) and len(pairs)==8
wall_ratios=[p['total_wall_ratio'] for p in pairs if p['passed']]
byte_ratios=[p['candidate']['total_npz_bytes']/p['baseline']['total_npz_bytes'] for p in pairs if p['passed']]
ratio=statistics.median(wall_ratios) if len(wall_ratios)==8 else None
byte_ratio=statistics.median(byte_ratios) if len(byte_ratios)==8 else None
performance=bool(integrity and ratio is not None and ratio<=.90)
disk=bool(integrity and byte_ratio is not None and byte_ratio<=1.50)
result=dict(schema=1,all_passed=integrity and performance and disk,source_manifest=reference(manifest),
    plan=reference(plan),checks=reference(checks),criteria=reference(criteria),pairs=pairs,total_pairs=len(pairs),
    integrity_passed=integrity,sensor_payload_bytes_identical=all(p['sensor_payload_bytes_identical'] for p in pairs),
    source_metadata_unchanged_except_archive_sha=all(p['source_metadata_unchanged_except_archive_sha'] for p in pairs),
    container_bytes_identical=all(p['candidate'].get('container_bytes_identical',False) for p in pairs),
    performance_improvement_passed=performance,disk_budget_passed=disk,
    improvement_statistic='median_of_all_pair_total_record_wall_ratios',pair_total_wall_ratios=wall_ratios,
    total_median_wall_ratio=ratio,total_wall_median_ratio_max=.90,
    disk_statistic='median_of_all_pair_total_npz_byte_ratios',pair_npz_byte_ratios=byte_ratios,
    median_npz_bytes_ratio=byte_ratio,npz_bytes_median_ratio_max=1.50,
    changed_prefix_controls=2,wall_sec=time.monotonic()-began,
    real_time_performance_accepted=False,full_task_passed=False,physical_steps=0,hardware_connected=False)
write_new(out/'results.json',result);storage.validate(out,expected=binding)
print(json.dumps(dict(all_passed=result['all_passed'],integrity=integrity,total_median_wall_ratio=ratio,
    median_npz_bytes_ratio=byte_ratio,wall_ratios=wall_ratios,byte_ratios=byte_ratios,output=str(out)),ensure_ascii=False))
if not result['all_passed']:raise SystemExit(2)
