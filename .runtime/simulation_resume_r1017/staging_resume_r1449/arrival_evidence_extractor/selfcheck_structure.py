"""Minimal synthetic record-format checks; no original algorithm is imported."""
import json
from pathlib import Path
import types

import numpy as np
import extract_arrival_evidence as tool


def write_json(path,value):path.write_text(json.dumps(value,sort_keys=True)+'\n')


def fixture(parent):
    root=parent/'arrival_input_capture';root.mkdir(parents=True)
    canonical,_=tool.binding();config=dict(synthetic_structure_fixture=True,
        observer_source=dict(path=tool.OBSERVER,sha256=canonical[tool.OBSERVER]),
        original_node_source=dict(path=tool.NODE,sha256=canonical[tool.NODE]))
    write_json(root/'configuration.json',config)
    arrays={};descriptors={}
    for name,value in [('rgb',np.arange(12,dtype=np.uint8).reshape(2,2,3)),('mask',np.ones((2,2),np.uint8)),
            ('valid',np.ones((2,2),bool)),('depth',np.ones((2,2),np.uint16)),
            ('intrinsics',np.array([2.,2.,1.,1.])),('transform',np.eye(4)),('plane',np.array([0.,0.,1.,0.]))]:
        import io
        stream=io.BytesIO();np.save(stream,value,allow_pickle=False);raw=stream.getvalue();digest=tool.sha(raw)
        path=root/('array_'+digest+'.npy')
        if not path.exists():path.write_bytes(raw)
        arrays[name]=dict(path=str(path),sha256=digest)
        descriptors[name]=dict(array=name,dtype=value.dtype.str,shape=list(value.shape))
    raw_hash=lambda name:tool.sha(np.load(arrays[name]['path'],allow_pickle=False).tobytes(order='C'))
    source=dict(source_ns=123,source_id='synthetic-source',binding_sha256='a'*64,
        rgb_sha256=raw_hash('rgb'),whole_mask_sha256=raw_hash('mask'),depth_sha256=raw_hash('depth'),
        raw_depth=descriptors['depth'],intrinsics=descriptors['intrinsics'],transform=descriptors['transform'],plane=descriptors['plane'])
    values=[('freeze_measured_face_input',dict(freeze_call_index=1,source=dict(fields=source),
        bgr=descriptors['rgb'],whole_mask=descriptors['mask'],rgb_valid=descriptors['valid'],deadline_monotonic=10.)),
        ('freeze_measured_face_return',dict(freeze_call_index=1,actual_return=None,
            actual_exception=dict(type='MeasuredFaceUnavailable',message='SYNTHETIC_FIXTURE_REASON'))),
        ('appearance_input',dict(frame_index=1,source_ns=234,rgb=descriptors['rgb'],mask=descriptors['mask'],rgb_valid=descriptors['valid'])),
        ('appearance_return',dict(frame_index=1,source_ns=234,actual_exception=None,actual_reference_after=None,
            actual_return=dict(appearance_match=False,code='SYNTHETIC_MATCHER_FAILURE',colour_distance=.538,contour_distance=.074))),
        ('observe_return',dict(frame_index=1,source_ns=234,confirmed=False,
            actual_exception=dict(type='ValueError',message='SYNTHETIC_ARRIVAL_FAILURE'),
            actual_evidence=dict(code='SYNTHETIC_ARRIVAL_FAILURE')))]
    receipts=[]
    for i,(kind,structure) in enumerate(values,1):
        path=root/('record_%04d.json'%i);write_json(path,dict(schema=1,index=i,kind=kind,
            observer_diagnostic_only=True,structure=structure,arrays=arrays));receipts.append(dict(path=str(path),sha256=tool.sha(path.read_bytes())))
    write_json(root/'results.json',dict(complete=True,processed_arrival_calls=1,observed_freeze_calls=1,
        errors=[],receipts=receipts,durable_records=5,enqueued_records=5,writer_thread_alive_at_seal=False,
        dropped_records=0,pending_bytes=0,inflight_frames=0,inflight_freeze_calls=0,unsealed_records=0))
    return root


def main():
    output=Path(__file__).resolve().parent/'structural_selfcheck_v2'
    output.mkdir();checks=[]
    good=fixture(output/'valid');value=tool.summarize(good)
    assert value['complete_observation'] and value['reference_integrity_passed']
    assert value['data_origin_label']=='synthetic_structure_fixture'
    assert value['freezes'][0]['source_ns']==123
    assert value['freezes'][0]['actual_exception']['message']=='SYNTHETIC_FIXTURE_REASON'
    assert all(value['freezes'][0]['source_declared_vs_actual_array_hashes'].values())
    assert value['first_matcher_failure']['actual_return']['code']=='SYNTHETIC_MATCHER_FAILURE'
    assert value['first_arrival_failure']['confirmed'] is False
    checks.append('valid_synthetic_fields_and_first_rejections')
    missing=fixture(output/'missing');(missing/'record_0001.json').unlink();value=tool.summarize(missing)
    assert not value['complete_observation'] and value['freezes'][0]['input_missing']
    assert value['freezes'][0].get('source_ns') is None
    checks.append('missing_input_is_not_inferred')
    changed=fixture(output/'changed_array');path=next(changed.glob('array_*.npy'));path.write_bytes(path.read_bytes()+b'!')
    value=tool.summarize(changed);assert not value['reference_integrity_passed'] and not value['complete_observation']
    checks.append('mutated_array_reference_rejected')
    wrong=fixture(output/'wrong_source');config=json.loads((wrong/'configuration.json').read_bytes());config['observer_source']['sha256']='0'*64
    write_json(wrong/'configuration.json',config);value=tool.summarize(wrong)
    assert not value['reference_integrity_passed'] and any(e['stage']=='configuration_binding' for e in value['extractor_errors'])
    checks.append('fixed1471_source_binding_checked')
    partial=fixture(output/'partial');sealed=json.loads((partial/'results.json').read_bytes());sealed.update(complete=False,writer_thread_alive_at_seal=True,unsealed_records=1)
    write_json(partial/'results.json',sealed);value=tool.summarize(partial)
    assert value['reference_integrity_passed'] and not value['complete_observation']
    checks.append('valid_partial_snapshot_is_not_complete')
    pending=fixture(output/'pending');path=pending/'record_0005.json';row=json.loads(path.read_bytes())
    row['structure'].update(actual_exception=None,actual_evidence=dict(qualified=False,reason='SYNTHETIC_COLLECTING_1_OF_3'))
    write_json(path,row);sealed=json.loads((pending/'results.json').read_bytes())
    sealed['receipts'][-1]['sha256']=tool.sha(path.read_bytes());write_json(pending/'results.json',sealed)
    value=tool.summarize(pending)
    assert value['complete_observation'] and value['first_arrival_failure'] is None
    assert value['first_unconfirmed_arrival_return']['actual_evidence']['reason']=='SYNTHETIC_COLLECTING_1_OF_3'
    checks.append('unconfirmed_normal_sample_is_not_called_arrival_rejection')
    result=dict(schema=1,synthetic_structure_only=True,checks=checks,passed=True,
        algorithms_or_replays_executed=0,physical_steps=0,hardware_connected=False,
        production_or_SV_modules_imported=False,task_or_grasp_acceptance_claimed=False)
    write_json(output/'results.json',result);print(json.dumps(result))


if __name__=='__main__':main()
