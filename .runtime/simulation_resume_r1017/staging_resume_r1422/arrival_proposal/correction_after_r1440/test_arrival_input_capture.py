"""Constructed-call contracts only; no image-algorithm or physical acceptance."""
from dataclasses import dataclass
import io
import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from simulation_validation import arrival_input_capture as m


class Stamp:
    def __init__(self,value):self.value=value
    def to_nsec(self):return self.value


class Message:
    _type='fixture/Image';_md5sum='explicit_fixture_only'
    def __init__(self,stamp,raw=b'fixture pixels'):
        self.header=types.SimpleNamespace(stamp=Stamp(stamp),seq=3,frame_id='camera_link')
        self.raw=raw
    def serialize(self,stream):stream.write(self.raw)


@dataclass
class Segmentation:
    candidates:list
    plane_base:np.ndarray
    metrics:dict


@pytest.fixture
def api(monkeypatch,tmp_path):
    monkeypatch.setenv('INTEGRATED_SANDBOX','1')
    monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[fixture-host]')
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(tmp_path))
    actual_readlink=m.os.readlink
    monkeypatch.setattr(m.os,'readlink',lambda p,*args,**kwargs:
        'net:[fixture-private]' if str(p)=='/proc/self/ns/net' else actual_readlink(p,*args,**kwargs))
    a=types.SimpleNamespace(calls=dict(pair=0,process=0,feedback=0,transform=0,observe=0,appearance=0,request=0),
        result=(True,None,None,dict(qualified=True)),error=None)
    a.rgb=np.arange(192,dtype=np.uint8).reshape(8,8,3)
    a.depth=np.ones((8,8),np.float32);a.mask=np.ones((8,8),np.uint8)
    a.valid=np.ones((8,8),bool);a.hist=np.ones((2,2),float)/4
    a.contour=np.array([[[0,0]],[[7,0]],[[7,7]],[[0,7]]],np.int32)
    class Reference:
        source_ns=10
        bgr=a.rgb;mask=a.mask;valid=a.valid;histogram=a.hist;contour=a.contour
        _features=None;measured_face=None
        def features(self,*args):raise AssertionError('observer must not invoke features')
    a.reference=Reference()
    confirmation_module=types.ModuleType('_fixture_arrival_confirmation')
    fragment_module=types.ModuleType('alicia_grasp_modes.arrival_fragment_group')
    def appearance(rgb,mask,histogram,contour,**kwargs):
        a.calls['appearance']+=1
        if a.error is not None:raise a.error
        return dict(appearance_match=True,code='FIXTURE_ORIGINAL')
    confirmation_module.match_observation_appearance=appearance
    fragment_module.match_observation_appearance=appearance
    monkeypatch.setitem(sys.modules,confirmation_module.__name__,confirmation_module)
    monkeypatch.setitem(sys.modules,fragment_module.__name__,fragment_module)
    class Confirmation:
        __module__=confirmation_module.__name__
        anchor=None;last=None;plane=np.array([0.,0.,1.,0.]);config=None
        histogram=a.hist;contour=a.contour;appearance_reference=a.reference
        def observe(self,result,rgb,depth,intrinsics,transform,source_ns,**kwargs):
            a.calls['observe']+=1
            confirmation_module.match_observation_appearance(rgb,a.mask,a.hist,a.contour,
                rgb_valid=a.valid,appearance_context=dict(source_ns=source_ns,
                    deadline_monotonic=100.,reference=a.reference))
            return a.result
    class Pair:
        def pair(self,color,depth,*args,**kwargs):
            a.calls['pair']+=1
            return dict(raw_arrivals=dict(color=dict(source_seq=3,arrival_monotonic_sec=12.),
                depth=dict(source_seq=3,arrival_monotonic_sec=12.01)),
                exact_pair_callback_monotonic_sec=12.02)
    a.module=types.SimpleNamespace(RgbdIngressTiming=Pair,ObservationArrivalConfirmation=Confirmation,
        MEASUREMENT_ACK_TOPIC='/fixture/measurement_ack')
    def transform(message):a.calls['transform']+=1;return np.eye(4)
    a.module.transform_matrix=transform
    class Node:
        def __init__(self):
            self._frame_arrivals=Pair();self.confirmation=Confirmation()
            self._observation_measurement=dict(request=dict(state='requalifying',arrival_stamp_ns=10,
                lease_id='fixture-lease',request_id='fixture-request'),confirmation=self.confirmation)
            self._observation_measurement_status=dict(state='requalifying',reason='FIXTURE')
        def _rgb_bracketed_feedback(self,stamp,epoch):
            a.calls['feedback']+=1;return ([(20,np.zeros(6)),(22,np.zeros(6))],
                (np.zeros(6),(20,np.zeros(6)),(22,np.zeros(6))))
        def _observation_measurement_request_cb(self,message):
            a.calls['request']+=1;return message
        def _process_observation_measurement(self,source):
            a.calls['process']+=1
            if source is None:return False
            self._rgb_bracketed_feedback(source[0].header.stamp.to_nsec(),9)
            tf=a.module.transform_matrix(Message(21,b'actual fixture transform'))
            return self.confirmation.observe(Segmentation([],np.zeros(4),{}),a.rgb,a.depth,
                [100.,100.,4.,4.],tf,source[0].header.stamp.to_nsec(),
                rgb_valid=a.valid,appearance_deadline_monotonic=100.)
    a.module.UnknownTabletopPerception=Node
    a.capture=m.install(a.module,tmp_path/'capture',enabled=True)
    a.node=Node();a.source=(Message(21,b'actual fixture RGB'),Message(21,b'actual fixture depth'))
    a.node._frame_arrivals.pair(*a.source,0,0.)
    a.confirmation_module=confirmation_module;a.fragment_module=fragment_module
    a.original_appearance=appearance
    yield a
    a.capture.close()


def records(api):
    return [json.loads(p.read_bytes()) for p in sorted(api.capture.output.glob('record_*.json'))]


def test_default_off_does_not_inspect_module_or_create_output(tmp_path):
    assert m.install(None,tmp_path/'absent') is None
    assert not (tmp_path/'absent').exists()


def test_nonboolean_activation_cannot_enable_capture(tmp_path):
    with pytest.raises(ValueError):m.install(None,tmp_path/'absent',enabled=1)
    assert not (tmp_path/'absent').exists()


def test_enabled_capture_preserves_original_return_object_and_every_callee_count(api):
    before=[x.copy() for x in (api.rgb,api.depth,api.mask,api.valid)]
    got=api.node._process_observation_measurement(api.source)
    assert got is api.result
    result=api.capture.close()
    assert result['complete'] and result['processed_arrival_frames']==1
    assert api.calls==dict(pair=1,process=1,feedback=1,transform=1,observe=1,appearance=1,request=0)
    for old,new in zip(before,(api.rgb,api.depth,api.mask,api.valid)):np.testing.assert_array_equal(old,new)


def test_original_exception_identity_is_preserved_through_all_observers(api):
    error=ValueError('declared original refusal');api.error=error
    with pytest.raises(ValueError) as observed:api.node._process_observation_measurement(api.source)
    assert observed.value is error and api.calls['appearance']==1 and api.calls['process']==1
    result=api.capture.close();assert result['complete']
    row=next(x for x in records(api) if x['kind']=='appearance_return')
    assert row['structure']['actual_exception']==dict(type='ValueError',message=str(error))


def test_both_actual_matcher_aliases_are_observed_and_restore_on_close(api):
    assert api.confirmation_module.match_observation_appearance is api.fragment_module.match_observation_appearance
    assert api.confirmation_module.match_observation_appearance is not api.original_appearance
    api.capture.close()
    assert api.confirmation_module.match_observation_appearance is api.original_appearance
    assert api.fragment_module.match_observation_appearance is api.original_appearance


def test_lazy_reference_features_are_not_created_by_the_observer(api):
    api.node._process_observation_measurement(api.source)
    result=api.capture.close();assert result['complete'] and api.reference._features is None
    row=next(x for x in records(api) if x['kind']=='appearance_return')
    assert row['structure']['actual_reference_after']['features_not_invoked'] is True


def test_actual_pair_receipt_is_not_recreated_at_processing_time(api):
    api.node._process_observation_measurement(api.source);api.capture.close()
    row=next(x for x in records(api) if x['kind']=='source')
    timing=row['structure']['actual_pair_timing']
    assert timing['exact_pair_callback_monotonic_sec']==12.02
    assert timing['raw_arrivals']['color']['arrival_monotonic_sec']==12.
    assert api.calls['pair']==1


def test_missing_original_pair_receipt_is_explicitly_incomplete_not_a_new_receipt(api):
    api.capture.pairs.clear()
    assert api.node._process_observation_measurement(api.source) is api.result
    result=api.capture.close()
    assert not result['complete'] and api.calls['pair']==1
    assert any('pair timing receipt missing' in x['message'] for x in result['errors'])


def test_frame_overflow_does_not_suppress_the_next_original_call(api,monkeypatch):
    monkeypatch.setattr(m,'MAX_FRAMES',1)
    assert api.node._process_observation_measurement(api.source) is api.result
    assert api.node._process_observation_measurement(api.source) is api.result
    result=api.capture.close()
    assert not result['complete'] and result['dropped_records']==1
    assert api.calls['process']==api.calls['feedback']==api.calls['transform']==api.calls['appearance']==2


def test_copy_error_keeps_original_result_and_invalidates_evidence(api,monkeypatch):
    def refuse(*args):raise RuntimeError('declared copy failure')
    monkeypatch.setattr(m._Copy,'value',refuse)
    assert api.node._process_observation_measurement(api.source) is api.result
    result=api.capture.close();assert not result['complete']
    assert api.calls['process']==api.calls['appearance']==1
    assert any(x['message']=='declared copy failure' for x in result['errors'])


def test_writer_error_keeps_original_result_and_invalidates_evidence(api,monkeypatch):
    original=m.reference
    def refuse_array(path):
        if Path(path).suffix=='.npy':raise OSError('declared writer readback failure')
        return original(path)
    monkeypatch.setattr(m,'reference',refuse_array)
    assert api.node._process_observation_measurement(api.source) is api.result
    result=api.capture.close();assert not result['complete']
    assert any(x['stage']=='writer' for x in result['errors'])


def test_array_reuse_is_lossless_and_request_ack_taps_are_observation_only(api):
    request=Message(21,b'exact fixture request')
    assert api.node._observation_measurement_request_cb(request) is request
    api.capture.observe_publication('/fixture/measurement_ack',b'exact fixture ACK',dict(type='fixture/String'))
    # The prelude is a separate callback group. Give its actual background
    # writer a bounded host-time drain before testing one processing burst.
    # This does not wait/retry inside an original algorithm call or enlarge
    # the observer's eight-item queue. An intentionally full queue is tested
    # separately as incomplete evidence, with original calls preserved.
    import time
    deadline=m._WALL_NS()+2_000_000_000
    while True:
        with api.capture.lock:
            drained=api.capture.pending==0 and api.capture.records==api.capture.written
        if drained:break
        if m._WALL_NS()>=deadline:pytest.fail('constructed prelude writer did not drain within host bound')
        time.sleep(.001)
    assert api.node._process_observation_measurement(api.source) is api.result
    result=api.capture.close()
    assert result['complete'] and result['array_reuses']>0
    assert api.calls['request']==1
    kinds={x['kind'] for x in records(api)}
    assert {'request_callback','request_callback_return','ack_publication','source','feedback','transform'}<=kinds
    for row in records(api):
        for ref in row['arrays'].values():
            path=Path(ref['path']);assert path.exists()
            assert m.reference(path)==ref
