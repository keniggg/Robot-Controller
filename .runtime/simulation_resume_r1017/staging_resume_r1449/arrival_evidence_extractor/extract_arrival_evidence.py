"""Read closed arrival observer records. Imports no production/SV algorithms."""
import argparse
from collections import Counter
import hashlib
import io
import json
from pathlib import Path
import re

MANIFEST=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/source_manifest_r1471.json')
MANIFEST_SHA='5d9cb0422da508855c5fa795bb2808feba02a822981ad056c008c71643eacfbb'
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
OBSERVER=str(W/'simulation_validation/arrival_input_capture.py')
NODE=str(W/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py')
MAX_FILE=34*1024**2
MAX_TOTAL=514*1024**2


def sha(raw):return hashlib.sha256(raw).hexdigest()


def read_file(path,limit=MAX_FILE,expected=None):
    path=Path(path)
    if not path.is_absolute() or path.resolve(strict=True)!=path or not path.is_file():
        raise ValueError('noncanonical evidence file: '+str(path))
    before=path.stat()
    if before.st_size>limit:raise ValueError('evidence file exceeds byte bound: '+str(path))
    with path.open('rb') as stream:raw=stream.read(limit+1)
    after=path.stat()
    identity=lambda s:(s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns)
    if len(raw)>limit or identity(before)!=identity(after):raise ValueError('evidence changed while reading: '+str(path))
    digest=sha(raw)
    if expected is not None and digest!=expected:raise ValueError('evidence SHA differs: '+str(path))
    return raw,dict(path=str(path),sha256=digest)


def load_json(path,limit=MAX_FILE,expected=None):
    raw,ref=read_file(path,limit,expected);return json.loads(raw),ref


def binding():
    value,ref=load_json(MANIFEST,16*1024**2,MANIFEST_SHA)
    return value['canonical_source_sha256'],ref


def error(errors,stage,exc):
    if len(errors)<32:errors.append(dict(stage=stage,type=type(exc).__name__,message=str(exc)[:1000]))


class Reader:
    def __init__(self,root,errors):
        self.root=root;self.errors=errors;self.verified={};self.bytes=0;self.raw_arrays={}

    def local(self,ref,pattern):
        if not isinstance(ref,dict) or set(ref)!={'path','sha256'}:raise ValueError('exact data reference required')
        path=Path(ref['path'])
        if path.parent!=self.root or not re.fullmatch(pattern,path.name):raise ValueError('reference escapes capture or name contract')
        return path

    def verify(self,ref,pattern,limit=MAX_FILE):
        path=self.local(ref,pattern);key=(str(path),ref['sha256'])
        if key not in self.verified:
            raw,actual=read_file(path,limit,ref['sha256'])
            self.bytes+=len(raw)
            if self.bytes>MAX_TOTAL:raise ValueError('capture verification byte bound exceeded')
            self.verified[key]=actual
        return path

    def array(self,record,value):
        if not isinstance(value,dict) or 'array' not in value:return None
        ref=record['arrays'][value['array']];path=self.verify(ref,r'array_[0-9a-f]{64}\.npy')
        if path.name!='array_'+ref['sha256']+'.npy':raise ValueError('array filename/content identity differs')
        key=(str(path),ref['sha256'])
        if key not in self.raw_arrays:
            # Only selected summary inputs are decoded. No pickle, algorithm,
            # image processing, TF query or original callable is involved.
            import numpy as np
            raw,_=read_file(path,MAX_FILE,ref['sha256']);array=np.load(io.BytesIO(raw),allow_pickle=False)
            if not isinstance(array,np.ndarray) or array.dtype.hasobject or array.nbytes>32*1024**2:
                raise ValueError('unsupported bounded capture array')
            self.raw_arrays[key]=dict(file=dict(ref),dtype=array.dtype.str,shape=list(array.shape),
                array_bytes=array.nbytes,c_order_array_sha256=sha(array.tobytes(order='C')))
        result=dict(self.raw_arrays[key])
        result['descriptor_matches']=result['dtype']==value.get('dtype') and result['shape']==value.get('shape')
        if not result['descriptor_matches']:raise ValueError('array descriptor and stored array differ')
        return result


def compact(value,record,reader,depth=0):
    """Preserve small original result fields; replace arrays/bytes by refs."""
    if depth>7:return dict(omitted='nested result exceeds summary depth')
    if isinstance(value,dict):
        if 'array' in value:return reader.array(record,value)
        if 'bytes_array' in value:
            return dict(serialized_bytes_omitted=True,array=reader.array(record,value['bytes_array']))
        if len(value)>80:return dict(omitted='mapping exceeds summary bound',keys=list(value)[:80])
        return {key:compact(v,record,reader,depth+1) for key,v in value.items()}
    if isinstance(value,list):
        if len(value)>32:return dict(omitted='list exceeds summary bound',items=len(value))
        return [compact(v,record,reader,depth+1) for v in value]
    if isinstance(value,str) and len(value)>3000:return dict(omitted='text exceeds summary bound',characters=len(value),sha256=sha(value.encode()))
    return value


def summarize(capture):
    canonical,manifest_ref=binding();root=Path(capture).resolve(strict=True)
    if root.name!='arrival_input_capture' or not root.is_dir():raise ValueError('arrival_input_capture directory required')
    errors=[];reader=Reader(root,errors);config={};sealed={};records=[];config_ref=sealed_ref=None
    try:
        config,config_ref=load_json(root/'configuration.json',1024**2)
        for key,path in [('observer_source',OBSERVER),('original_node_source',NODE)]:
            if config.get(key)!=dict(path=path,sha256=canonical[path]):raise ValueError(key+' does not match fixed1471')
    except (OSError,ValueError,KeyError,TypeError) as exc:error(errors,'configuration_binding',exc)
    try:sealed,sealed_ref=load_json(root/'results.json',4*1024**2)
    except (OSError,ValueError,TypeError) as exc:error(errors,'observer_summary',exc)
    receipts=sealed.get('receipts',[])
    if not isinstance(receipts,list) or len(receipts)>2048:raise ValueError('bounded capture receipt list required')
    seen=set()
    for ref in receipts:
        try:
            path=reader.verify(ref,r'record_[0-9]{4}\.json');record,_=load_json(path,MAX_FILE,ref['sha256'])
            i=record['index']
            if (type(i) is not int or not 1<=i<=2048 or i in seen
                    or path.name!='record_%04d.json'%i or record.get('schema')!=1
                    or record.get('observer_diagnostic_only') is not True
                    or not isinstance(record.get('kind'),str) or not isinstance(record.get('structure'),dict)
                    or not isinstance(record.get('arrays'),dict)):raise ValueError('invalid capture record identity')
            seen.add(i)
            for array_ref in record['arrays'].values():
                ap=reader.verify(array_ref,r'array_[0-9a-f]{64}\.npy')
                if ap.name!='array_'+array_ref['sha256']+'.npy':raise ValueError('array filename/content identity differs')
            record['_reference']=dict(ref);records.append(record)
        except (OSError,ValueError,KeyError,TypeError) as exc:error(errors,'record_reference',exc)
    records.sort(key=lambda row:row['index'])
    if len(records)!=sealed.get('durable_records',0):error(errors,'record_count',ValueError('verified records differ from sealed durable count'))
    actual_files={p.name for p in root.glob('record_[0-9][0-9][0-9][0-9].json')}
    listed_files={Path(r['_reference']['path']).name for r in records}
    if actual_files!=listed_files:error(errors,'post_seal_files',ValueError('unlisted or missing record files; observer summary is only its sealed snapshot'))
    freezes={};matcher_inputs={};first_matcher=first_arrival=first_unconfirmed=None
    for record in records:
        kind=record['kind'];s=record['structure']
        try:
            if kind in ('freeze_measured_face_input','freeze_measured_face_return'):
                i=s['freeze_call_index'];entry=freezes.setdefault(i,dict(freeze_call_index=i))
                if kind.endswith('_input'):
                    source=s['source']['fields']
                    entry.update(input_record=record['_reference'],source_ns=source.get('source_ns'),
                        source_id=source.get('source_id'),source_binding_sha256=source.get('binding_sha256'),
                        source_declared_hashes={k:source.get(k) for k in ['rgb_sha256','whole_mask_sha256','depth_sha256']},
                        request_callback_entered_wall_ns=s.get('request_callback_entered_wall_ns'),
                        original_function=s.get('original_function'),deadline_monotonic=s.get('deadline_monotonic'),
                        arrays={name:reader.array(record,s.get(name)) for name in ['bgr','whole_mask','rgb_valid']},
                        source_arrays={name:reader.array(record,source.get(name)) for name in ['raw_depth','intrinsics','transform','plane']})
                else:entry.update(return_record=record['_reference'],actual_exception=s.get('actual_exception'),
                    actual_return=compact(s.get('actual_return'),record,reader))
            elif kind=='appearance_input':
                key=(s.get('frame_index'),s.get('source_ns'));matcher_inputs.setdefault(key,[]).append(record)
            elif kind=='appearance_return':
                key=(s.get('frame_index'),s.get('source_ns'));pending=matcher_inputs.get(key,[])
                paired=pending.pop() if pending else None
                result=s.get('actual_return')
                failed=s.get('actual_exception') is not None or (isinstance(result,dict) and result.get('appearance_match') is False)
                if failed and first_matcher is None:
                    first_matcher=dict(record=record['_reference'],frame_index=s.get('frame_index'),source_ns=s.get('source_ns'),
                        actual_exception=s.get('actual_exception'),actual_return=compact(result,record,reader),
                        original_reference_after=compact(s.get('actual_reference_after'),record,reader),
                        input_record=paired['_reference'] if paired else None,input_missing=paired is None)
                    if paired:
                        value=paired['structure'];first_matcher['input_arrays']={name:reader.array(paired,value.get(name)) for name in ['rgb','mask','rgb_valid']}
            elif kind=='observe_return':
                # confirmed=False can be the normal first/second sample of
                # three-frame qualification. It is not an arrival rejection.
                failed=s.get('actual_exception') is not None
                if s.get('confirmed') is False and first_unconfirmed is None:
                    first_unconfirmed=dict(record=record['_reference'],frame_index=s.get('frame_index'),source_ns=s.get('source_ns'),
                        confirmed=False,actual_exception=s.get('actual_exception'),
                        actual_evidence=compact(s.get('actual_evidence'),record,reader),
                        classification='unconfirmed return; not by itself a rejection')
                if failed and first_arrival is None:
                    first_arrival=dict(record=record['_reference'],frame_index=s.get('frame_index'),source_ns=s.get('source_ns'),
                        confirmed=s.get('confirmed'),actual_exception=s.get('actual_exception'),
                        actual_evidence=compact(s.get('actual_evidence'),record,reader))
        except (OSError,ValueError,KeyError,TypeError) as exc:error(errors,'selected_summary',exc)
    frozen=[]
    for i,entry in sorted(freezes.items()):
        entry['input_missing']='input_record' not in entry;entry['return_missing']='return_record' not in entry
        if entry['input_missing'] or entry['return_missing']:error(errors,'freeze_pair',ValueError('missing actual freeze input/return for call '+str(i)))
        if not entry['input_missing']:
            roles=[('rgb_sha256',entry['arrays']['bgr']),('whole_mask_sha256',entry['arrays']['whole_mask']),
                   ('depth_sha256',entry['source_arrays']['raw_depth'])]
            entry['source_declared_vs_actual_array_hashes']={name:(array['c_order_array_sha256']==entry['source_declared_hashes'][name]
                if array is not None else None) for name,array in roles}
        frozen.append(entry)
    if len(frozen)!=sealed.get('observed_freeze_calls',0):error(errors,'freeze_count',ValueError('freeze record pairs differ from observer count'))
    fields=['complete','processed_arrival_calls','processed_arrival_frames','source_counter_semantics','observed_freeze_calls',
        'inflight_frames','inflight_freeze_calls','enqueued_records','durable_records','dropped_records','pending_bytes',
        'writer_thread_alive_at_seal','unsealed_records','observer_close_wait_budget_sec','summary_is_frozen_snapshot','errors']
    summary={k:sealed.get(k) for k in fields}
    sealed_clean=(sealed.get('complete') is True and sealed.get('errors')==[]
        and sealed.get('writer_thread_alive_at_seal') is False
        and all(sealed.get(k)==0 for k in ('dropped_records','pending_bytes','inflight_frames','inflight_freeze_calls','unsealed_records'))
        and sealed.get('enqueued_records')==sealed.get('durable_records')==len(records))
    return dict(schema=1,kind='read_only_arrival_evidence_summary',capture=str(root),fixed_source_manifest=manifest_ref,
        configuration=config_ref,observer_results=sealed_ref,observer=summary,
        reference_integrity_passed=not errors,extractor_errors=errors,
        complete_observation=sealed_clean and not errors,
        data_origin_label='synthetic_structure_fixture' if config.get('synthetic_structure_fixture') is True else 'runtime_records_not_independently_authenticated',
        verified_record_count=len(records),verified_unique_files=len(reader.verified),verified_file_bytes=reader.bytes,
        record_kinds=dict(Counter(r['kind'] for r in records)),freezes=frozen,
        first_matcher_failure=first_matcher,first_arrival_failure=first_arrival,
        first_unconfirmed_arrival_return=first_unconfirmed,
        missing_events_not_inferred=True,serialized_bytes_not_printed=True,
        original_run_execution_audit_verified_by_this_tool=False,
        production_or_SV_algorithm_imported=False,replay_or_physical_or_hardware_executed=False)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--output',type=Path);a=p.parse_args();result=summarize(a.capture)
    payload=json.dumps(result,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+'\n'
    if a.output:
        destination=a.output.resolve();root=Path(result['capture'])
        if destination==root or root in destination.parents:raise ValueError('summary output must stay outside immutable capture input')
        with a.output.open('x') as stream:stream.write(payload)
        print(json.dumps(dict(output=str(a.output),reference_integrity_passed=result['reference_integrity_passed'],
            complete_observation=result['complete_observation'],freeze_calls=len(result['freezes']))))
    else:print(payload,end='')


if __name__=='__main__':main()
