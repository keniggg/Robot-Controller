"""One actual frozen packet pair, one declared storage mode, zero physics."""
import argparse,json,os,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation import sensor_stream as module
from simulation_validation.sensor_stream_storage_policy import array_identity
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
assert (original.storage_policy is not None)==(a.mode=='on')
assert (derived.storage_policy is not None)==(a.mode=='on')
real=module.load_packet;readbacks=[]
def observed(path):
    readbacks.append(str(path));return real(path)
module.load_packet=observed
tick=time.perf_counter_ns();cpu=time.process_time_ns()
proof=original.append((arrays,meta),simulation_time=meta['simulation_time_sec'],cycle=0,frame_index=0)
original_sec=(time.perf_counter_ns()-tick)/1e9;original_cpu_sec=(time.process_time_ns()-cpu)/1e9
tick=time.perf_counter_ns();cpu=time.process_time_ns()
derived.append((expected_arrays,expected_meta),simulation_time=expected_meta['simulation_time_sec'],
               cycle=0,frame_index=0,reuse_archive=proof)
derived_sec=(time.perf_counter_ns()-tick)/1e9;derived_cpu_sec=(time.process_time_ns()-cpu)/1e9
src=original.directory/'frame_000000';dst=derived.directory/'frame_000000'
actual_meta,actual_arrays=real(dst);source_meta,source_arrays=real(src)
same_inode=(src/'sensor.npz').stat().st_ino==(dst/'sensor.npz').stat().st_ino
storage=derived.metrics().get('storage_policy',{})
bytes_identical=bool(reference(src/'sensor.npz')['sha256']==sample['original_archive']['sha256']
    and reference(dst/'sensor.npz')['sha256']==sample['derived_archive']['sha256']
    and source_meta==meta and actual_meta==expected_meta
    and array_identity(source_arrays)==array_identity(arrays)
    and array_identity(actual_arrays)==array_identity(expected_arrays))
reused=int(storage.get('reused',0));expected_reuse=int(a.mode=='on' and sample['expected_eligible'])
integrity=bool(bytes_identical and len(readbacks)==2 and reused==expected_reuse and same_inode==bool(expected_reuse))
result=dict(schema=1,mode=a.mode,frame_index=a.sample_index,integrity_passed=integrity,
    source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']),bytes_identical=bytes_identical,
    original_append_sec=original_sec,derived_append_sec=derived_sec,original_append_cpu_sec=original_cpu_sec,
    derived_append_cpu_sec=derived_cpu_sec,stream_construction_sec=construction_sec,
    required_readbacks=len(readbacks),readback_paths=readbacks,storage_metrics=storage,reused=reused,
    same_inode=same_inode,source_stamps_changed=False,physical_steps=0,hardware_connected=False,
    scope='actual frozen RGB-D packet storage; local record index0, original sequence/stamp/time preserved; not camera or task replay',
    original_archive=reference(src/'sensor.npz'),original_metadata=reference(src/'sensor.json'),
    archive=reference(dst/'sensor.npz'),metadata=reference(dst/'sensor.json'),
    storage_events=reference(derived.directory/'storage_reuse.jsonl') if (derived.directory/'storage_reuse.jsonl').exists() else None,
    helper=reference(__file__))
write_new(out/'results.json',result)
print(json.dumps(dict(mode=a.mode,frame_index=a.sample_index,integrity=integrity,derived_sec=derived_sec,reused=reused)))
if not integrity:raise SystemExit(2)
