"""Constructed freeze-call observation; no common-face/physical acceptance."""
import hashlib
import json
from pathlib import Path
import types
import threading

import numpy as np
import pytest

from simulation_validation import arrival_input_capture as m
from test_arrival_input_capture import api, Message, records


@pytest.fixture
def freeze_api(api,monkeypatch,tmp_path):
    # The existing 12-case fixture has no freeze alias. Preserve that scope,
    # restore it, then install this extension around an explicit fixture call.
    api.capture.close()
    api.freeze_calls=api.check_calls=api.clock_calls=api.swallowed=0
    api.freeze_error=None;api.mutate_rgb=False
    class MeasuredFaceUnavailable(ValueError):pass
    api.unavailable_type=MeasuredFaceUnavailable
    raw=np.arange(64,dtype=np.uint16).reshape(8,8)
    api.measured_source=types.SimpleNamespace(raw_depth=raw,encoding='16UC1',depth_scale=.0001,
        intrinsics=np.array([100.,100.,4.,4.]),transform=np.eye(4),plane=np.array([0.,0.,1.,0.]),
        config_json='{"explicit_fixture_only":true}',source_ns=10,source_id='fixture-source',
        rgb_sha256='a'*64,whole_mask_sha256='b'*64,depth_sha256='c'*64,binding_sha256='d'*64)
    def forbidden_depth():raise AssertionError('observer must not invoke metric_depth')
    api.measured_source.metric_depth=forbidden_depth
    def check():api.check_calls+=1
    def clock():api.clock_calls+=1;return 25.
    api.check=check;api.clock=clock
    api.freeze_result=types.SimpleNamespace(source=api.measured_source,
        reference=types.SimpleNamespace(digest='fixture-dense-reference',source_stamp_ns=10),
        audit_json='{"geometry_authority":false}')
    def original(source,bgr,whole_mask,rgb_valid,*,check_current,deadline_monotonic,clock=clock):
        api.freeze_calls+=1
        assert source is api.measured_source and bgr is api.rgb and whole_mask is api.mask and rgb_valid is api.valid
        assert check_current is api.check and clock is api.clock and deadline_monotonic==100.
        check_current();clock()
        if api.mutate_rgb:bgr[0,0,0]=255
        if api.freeze_error is not None:raise api.freeze_error
        return api.freeze_result
    api.original_freeze=original
    monkeypatch.setattr(api.module,'freeze_measured_face',original,raising=False)
    def request(node,message):
        api.calls['request']+=1
        try:
            return api.module.freeze_measured_face(api.measured_source,api.rgb,api.mask,api.valid,
                check_current=api.check,deadline_monotonic=100.,clock=api.clock)
        except MeasuredFaceUnavailable:
            # Same outer-catch contract as production: optional failure is
            # consumed here; the observer cannot turn it into an outer error.
            api.swallowed+=1;return message
    monkeypatch.setattr(api.module.UnknownTabletopPerception,'_observation_measurement_request_cb',request)
    api.capture=m.install(api.module,tmp_path/'freeze_capture',enabled=True)
    yield api
    api.capture.close()


def direct(api,*,explicit_clock=True):
    kwargs=dict(check_current=api.check,deadline_monotonic=100.)
    if explicit_clock:kwargs['clock']=api.clock
    return api.module.freeze_measured_face(api.measured_source,api.rgb,api.mask,api.valid,**kwargs)


def kind(api,name):return next(row for row in records(api) if row['kind']==name)


def restored_array(row,value):return np.load(row['arrays'][value['array']]['path'],allow_pickle=False)


def test_premotion_swallowed_unavailable_is_captured_without_changing_outer_catch(freeze_api):
    api=freeze_api;error=api.unavailable_type('measured_face_complete_core_required');api.freeze_error=error
    message=Message(20,b'exact fixture executing request')
    assert api.node._observation_measurement_request_cb(message) is message
    summary=api.capture.close()
    assert summary['complete'] and summary['observed_freeze_calls']==1 and summary['processed_arrival_frames']==0
    assert api.freeze_calls==api.check_calls==api.clock_calls==api.swallowed==api.calls['request']==1
    row=kind(api,'freeze_measured_face_return')['structure']
    assert row['actual_exception']==dict(type='MeasuredFaceUnavailable',message=str(error))
    assert row['actual_return'] is None
    request_return=kind(api,'request_callback_return')['structure']
    assert request_return['original_exception'] is None
    assert row['request_callback_entered_wall_ns']==request_return['entered_wall_ns']


def test_uncaught_original_exception_identity_and_single_call_are_preserved(freeze_api):
    api=freeze_api;error=ValueError('observation_appearance_deadline_exceeded');api.freeze_error=error
    with pytest.raises(ValueError) as caught:direct(api)
    assert caught.value is error and api.freeze_calls==api.check_calls==api.clock_calls==1
    assert api.capture.close()['complete']
    row=kind(api,'freeze_measured_face_return')['structure']
    assert row['actual_exception']==dict(type='ValueError',message=str(error))


def test_success_preserves_exact_result_and_does_not_create_optional_features(freeze_api):
    api=freeze_api
    assert direct(api) is api.freeze_result
    assert api.capture.close()['complete']
    assert api.freeze_calls==api.check_calls==api.clock_calls==1 and api.reference._features is None
    row=kind(api,'freeze_measured_face_return')['structure']['actual_return']
    assert row['source_is_actual_input'] and row['source_binding_sha256']=='d'*64
    assert row['reference_digest']=='fixture-dense-reference' and not row['complete_common_face_replay_claimed']


def test_default_clock_is_described_without_invocation_by_observer(freeze_api):
    api=freeze_api;assert direct(api,explicit_clock=False) is api.freeze_result
    api.capture.close();row=kind(api,'freeze_measured_face_input')['structure']
    assert row['clock_explicitly_supplied'] is False and row['clock']['callable']
    assert api.clock_calls==api.check_calls==1


def test_all_premotion_original_arrays_and_source_fields_are_losslessly_saved(freeze_api):
    api=freeze_api;direct(api);assert api.capture.close()['complete']
    row=kind(api,'freeze_measured_face_input');value=row['structure'];source=value['source']['fields']
    for name,expected in [('bgr',api.rgb),('whole_mask',api.mask),('rgb_valid',api.valid)]:
        actual=restored_array(row,value[name]);assert actual.dtype==expected.dtype and actual.shape==expected.shape
        assert actual.tobytes()==expected.tobytes()
    for name in ['raw_depth','intrinsics','transform','plane']:
        expected=getattr(api.measured_source,name);actual=restored_array(row,source[name])
        assert actual.dtype==expected.dtype and actual.shape==expected.shape and actual.tobytes()==expected.tobytes()
    for name in ['encoding','depth_scale','config_json','source_ns','source_id','rgb_sha256',
                 'whole_mask_sha256','depth_sha256','binding_sha256']:
        assert source[name]==getattr(api.measured_source,name)
    assert value['source']['metric_depth_not_invoked'] and value['features_tf_depth_conversion_not_invoked']


def test_actual_freeze_function_source_and_forwarded_callable_references_are_recorded(freeze_api):
    api=freeze_api;direct(api);api.capture.close();row=kind(api,'freeze_measured_face_input')['structure']
    ref=row['original_function']['source'];path=Path(ref['path'])
    assert hashlib.sha256(path.read_bytes()).hexdigest()==ref['sha256']
    assert row['original_function']['qualname']==api.original_freeze.__qualname__
    assert row['check_current']['qualname']==api.check.__qualname__ and row['clock']['qualname']==api.clock.__qualname__
    assert row['positional_argument_count']==4 and row['keyword_argument_names']['tuple']==['check_current','deadline_monotonic','clock']


def test_observer_snapshot_precedes_original_mutation(freeze_api):
    api=freeze_api;before=api.rgb.copy();api.mutate_rgb=True
    assert direct(api) is api.freeze_result
    api.capture.close();row=kind(api,'freeze_measured_face_input')
    assert restored_array(row,row['structure']['bgr']).tobytes()==before.tobytes()
    assert api.rgb[0,0,0]==255


def test_capture_input_failure_invalidates_dataset_and_keeps_original_result(freeze_api,monkeypatch):
    api=freeze_api
    def reject(value):raise RuntimeError('declared freeze observer source-copy failure')
    monkeypatch.setattr(m,'_measured_source',reject)
    assert direct(api) is api.freeze_result and api.freeze_calls==1
    summary=api.capture.close();assert not summary['complete'] and summary['inflight_freeze_calls']==0
    assert any(x['message']=='declared freeze observer source-copy failure' for x in summary['errors'])


def test_declared_queue_overflow_never_suppresses_original_freeze(freeze_api,monkeypatch):
    api=freeze_api;assert api.capture.queue.maxsize==32
    config=json.loads((api.capture.output/'configuration.json').read_bytes())
    assert config['queue_items']==32 and config['maximum_pending_bytes']==64*1024**2
    monkeypatch.setattr(api.capture.queue,'full',lambda:True)
    assert direct(api) is api.freeze_result and api.freeze_calls==1
    summary=api.capture.close();assert not summary['complete'] and summary['dropped_records']>=2


def test_freeze_call_bound_is_evidence_incomplete_and_original_still_runs(freeze_api):
    api=freeze_api;api.capture.freeze_calls=m.MAX_FREEZE_CALLS
    assert direct(api) is api.freeze_result and api.freeze_calls==1
    summary=api.capture.close();assert not summary['complete']
    assert any('freeze call limit' in row['message'] for row in summary['errors'])


def test_request_freeze_ack_prelude_needs_no_writer_scheduling_assumption(freeze_api):
    api=freeze_api
    assert api.node._observation_measurement_request_cb(Message(20,b'exact request')) is api.freeze_result
    api.capture.observe_publication('/fixture/measurement_ack',b'exact ACK',dict(type='fixture/String'))
    # Four request+freeze rows and one ACK fit the unchanged eight-item queue
    # even if the writer has not run. No production drain or lease extension.
    summary=api.capture.close();assert summary['complete'] and summary['enqueued_records']==5
    assert {'request_callback','request_callback_return','freeze_measured_face_input',
        'freeze_measured_face_return','ack_publication'}=={row['kind'] for row in records(api)}


def test_close_restores_only_original_alias_and_keeps_later_original_calls(freeze_api):
    api=freeze_api;assert api.module.freeze_measured_face is not api.original_freeze
    direct(api);summary=api.capture.close()
    assert summary['complete'] and api.module.freeze_measured_face is api.original_freeze
    assert direct(api) is api.freeze_result and api.freeze_calls==2
    assert api.capture.close() is summary


@pytest.mark.parametrize('queue_full',[False,True])
def test_one_total_close_budget_preserves_exception_and_seals_immutable_incomplete_snapshot(
        freeze_api,monkeypatch,tmp_path,queue_full):
    api=freeze_api;api.capture.close();started=threading.Event();release=threading.Event()
    def stalled_writer(capture):
        started.set();release.wait(8.)
        # A delayed diagnostic worker may finish after the bounded seal. It
        # must not mutate either returned summary or its persisted snapshot.
        with capture.lock:
            capture.written+=1
            capture.receipts.append(dict(path='constructed-late-write',sha256='e'*64))
            capture.errors.append(dict(stage='constructed_late',type='ValueError',message='after seal'))
    monkeypatch.setattr(m.ArrivalCapture,'_writer',stalled_writer)
    api.capture=m.install(api.module,tmp_path/'stalled_capture',enabled=True)
    assert started.wait(1.)
    error=ValueError('retained original freeze failure');api.freeze_error=error
    with pytest.raises(ValueError) as caught:direct(api)
    assert caught.value is error and api.freeze_calls==1
    if queue_full:
        for i in range(api.capture.queue.maxsize-api.capture.queue.qsize()):
            api.capture.enqueue('constructed_queue_fill',dict(index=i))
        assert api.capture.queue.full()
    began=m._WALL_NS()
    try:
        summary=api.capture.close();elapsed=(m._WALL_NS()-began)/1e9
        assert elapsed<3. and summary['observer_close_wait_budget_sec']==2.
        assert not summary['complete'] and summary['writer_thread_alive_at_seal']
        assert summary['unsealed_records']>0 and summary['summary_is_frozen_snapshot']
        frozen=json.dumps(summary,sort_keys=True);raw=(api.capture.output/'results.json').read_bytes()
    finally:
        release.set();api.capture.thread.join(2.)
    assert not api.capture.thread.is_alive()
    assert json.dumps(summary,sort_keys=True)==frozen
    assert (api.capture.output/'results.json').read_bytes()==raw
    assert api.capture.close() is summary
