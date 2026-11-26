"""One frozen real packet pair with unchanged logical bytes, zero physics."""
import argparse,json,os,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation import sensor_stream as module
from simulation_validation.sensor_stream_storage_policy import array_identity,metadata_identity
from simulation_validation.unknown_packet import load_packet
assert os.environ.get('INTEGRATED_SANDBOX')=='1'
p=argparse.ArgumentParser();p.add_argument('--criteria',type=Path,required=True)
p.add_argument('--sample-index',type=int,required=True);p.add_argument('--mode',choices=['off','on'],required=True);a=p.parse_args()
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);criteria=json.loads(a.criteria.read_bytes())
sample=next(x for x in criteria['inputs'] if x['frame_index']==a.sample_index)
for key in ['original_metadata','original_archive','derived_metadata','derived_archive']:checked_path(sample[key])
meta,arrays=load_packet(checked_path(sample['original_metadata']).parent)
expected_meta,expected_arrays=load_packet(checked_path(sample['derived_metadata']).parent)
tick=time.perf_counter_ns();original=module.SensorStream(out/'public_sensor_stream',meta['run_id'])
derived=module.SensorStream(out/'derived_sensor_stream',meta['run_id']);construction_sec=(time.perf_counter_ns()-tick)/1e9
assert (original.codec is not None)==(a.mode=='on') and (derived.codec is not None)==(a.mode=='on')
assert original.storage_policy is None and derived.storage_policy is None
real=module.load_packet;readbacks=[]
def observed(path):
    readbacks.append(str(path));return real(path)
module.load_packet=observed
tick=time.perf_counter_ns();cpu=time.process_time_ns()
original.append((arrays,meta),simulation_time=meta['simulation_time_sec'],cycle=0,frame_index=0)
original_sec=(time.perf_counter_ns()-tick)/1e9;original_cpu_sec=(time.process_time_ns()-cpu)/1e9
tick=time.perf_counter_ns();cpu=time.process_time_ns()
derived.append((expected_arrays,expected_meta),simulation_time=expected_meta['simulation_time_sec'],cycle=0,frame_index=0)
derived_sec=(time.perf_counter_ns()-tick)/1e9;derived_cpu_sec=(time.process_time_ns()-cpu)/1e9
src=original.directory/'frame_000000';dst=derived.directory/'frame_000000'
actual_meta,actual_arrays=real(dst);source_meta,source_arrays=real(src)
payload_same=array_identity(source_arrays)==array_identity(arrays) and array_identity(actual_arrays)==array_identity(expected_arrays)
metadata_same=metadata_identity(source_meta)==metadata_identity(meta) and metadata_identity(actual_meta)==metadata_identity(expected_meta)
same_inode=(src/'sensor.npz').stat().st_ino==(dst/'sensor.npz').stat().st_ino
source_container_same=reference(src/'sensor.npz')['sha256']==sample['original_archive']['sha256']
derived_container_same=reference(dst/'sensor.npz')['sha256']==sample['derived_archive']['sha256']
storage=derived.metrics().get('storage_codec')
integrity=bool(payload_same and metadata_same and len(readbacks)==2 and not same_inode
    and (a.mode=='on' or (source_container_same and derived_container_same))
    and ((storage is not None)==(a.mode=='on')))
result=dict(schema=1,mode=a.mode,frame_index=a.sample_index,integrity_passed=integrity,
    source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']),sensor_payload_bytes_identical=bool(payload_same),
    source_metadata_unchanged_except_archive_sha=bool(metadata_same),source_container_bytes_identical=source_container_same,
    derived_container_bytes_identical=derived_container_same,container_bytes_identical=source_container_same and derived_container_same,
    original_append_sec=original_sec,derived_append_sec=derived_sec,original_append_cpu_sec=original_cpu_sec,
    derived_append_cpu_sec=derived_cpu_sec,stream_construction_sec=construction_sec,
    total_npz_bytes=(src/'sensor.npz').stat().st_size+(dst/'sensor.npz').stat().st_size,
    required_readbacks=len(readbacks),readback_paths=readbacks,storage_metrics=storage,
    same_inode=same_inode,source_stamps_changed=False,physical_steps=0,hardware_connected=False,
    scope='actual frozen RGB-D payload storage; only NPZ compression differs; local record index0, source sequence/stamp/time unchanged',
    original_archive=reference(src/'sensor.npz'),original_metadata=reference(src/'sensor.json'),
    archive=reference(dst/'sensor.npz'),metadata=reference(dst/'sensor.json'),
    codec_events=reference(derived.directory/'codec_events.jsonl') if (derived.directory/'codec_events.jsonl').exists() else None,
    helper=reference(__file__))
write_new(out/'results.json',result)
print(json.dumps(dict(mode=a.mode,frame_index=a.sample_index,integrity=integrity,total_sec=original_sec+derived_sec,npz_bytes=result['total_npz_bytes'])))
if not integrity:raise SystemExit(2)
