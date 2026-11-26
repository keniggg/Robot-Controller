"""Constructed capture roundtrip; not sensor or grasp acceptance."""
from types import SimpleNamespace
import numpy as np
from simulation_validation.segmentation_capture import SegmentationCapture,load_record
from alicia_grasp_modes.tabletop import Candidate,Config


def test_capture_is_pre_call_copy_and_preserves_exact_arguments(tmp_path):
    depth=np.arange(20,dtype=np.float32).reshape(4,5)
    candidate=Candidate(np.zeros((4,5),np.uint8),np.zeros(2),(0,0,4,5),np.zeros(3),np.ones(3),np.ones(3),.2,.8,{'a':np.float64(.1)},np.zeros((4,3)))
    seen=[]
    def original(*args,**kwargs):seen.append(args[0].copy());return 'original-output'
    module=SimpleNamespace(segment_with_support_fallback=original)
    observer=SegmentationCapture(module,tmp_path/'capture',lambda:123456789123456789)
    assert module.segment_with_support_fallback(depth,(1.,2.,3.,4.),np.eye(4),Config(),anchor=candidate,prefer_current_support=True)=='original-output'
    depth[:]=99;candidate.mask[:]=1
    observer.save_failure({'first_loss':{'reason':'constructed failure'}})
    import json
    data=json.loads((tmp_path/'capture/capture.json').read_text())
    args,kwargs=load_record(data['records'][0])
    assert np.array_equal(args[0],seen[0]) and args[0].dtype==np.float32
    assert not kwargs['anchor'].mask.any() and kwargs['prefer_current_support'] is True
    assert isinstance(args[3],Config) and args[1]==(1.,2.,3.,4.)
    assert data['records'][0]['timing']['source_clock_ns']==123456789123456789


def test_profile_preserves_exception_and_unregisters_gc_observer(tmp_path):
    import gc,json,pytest
    callbacks=list(gc.callbacks)
    def original(*args,**kwargs):
        gc.collect(0)
        raise ValueError('original rejection')
    module=SimpleNamespace(segment_with_support_fallback=original)
    observer=SegmentationCapture(module,tmp_path/'capture',lambda:12,profile=True)
    try:
        with pytest.raises(ValueError,match='original rejection'):
            module.segment_with_support_fallback(np.zeros((2,2)))
        observer.save_failure({'first_loss':{'reason':'constructed rejection'}})
        data=json.loads((tmp_path/'capture/capture.json').read_text())
        assert data['records'][0]['timing']['exception']=="ValueError('original rejection')"
        assert data['profile_enabled'] is True and data['gc_events']
        assert data['records'][0]['profile']['sha256']
        scheduling=data['records'][0]['timing']['scheduling']
        assert scheduling['before']['native_thread_id']==scheduling['after']['native_thread_id']
        assert scheduling['delta']['thread_cpu_ns']>=0
        assert scheduling['delta']['major_faults']>=0
    finally:observer.close()
    assert gc.callbacks==callbacks and module.segment_with_support_fallback is original


def test_scheduling_unavailable_values_remain_unknown():
    from simulation_validation.segmentation_capture import scheduling_delta
    keys=['process_cpu_ns','thread_cpu_ns','user_cpu_ns','system_cpu_ns','voluntary_context_switches',
          'involuntary_context_switches','minor_faults','major_faults',
          'scheduler_runtime_ns','runqueue_wait_ns','timeslices']
    before=dict.fromkeys(keys,12);after=dict.fromkeys(keys,17)
    before['runqueue_wait_ns']=None
    delta=scheduling_delta(before,after)
    assert delta['runqueue_wait_ns'] is None
    assert all(value==5 for key,value in delta.items() if key!='runqueue_wait_ns')


def test_rgb_capture_preserves_arguments_exception_and_separate_artifacts(tmp_path):
    import gc,json,pytest
    callbacks=list(gc.callbacks);seen=[]
    bgr=np.arange(60,dtype=np.uint8).reshape(4,5,3)
    valid=np.ones((4,5),bool)
    def segment(*args,**kwargs):return 'unchanged depth function'
    def refine(*args,**kwargs):
        seen.append((args,kwargs))
        raise ValueError('original RGB rejection')
    module=SimpleNamespace(segment_with_support_fallback=segment,refine_candidate=refine)
    observer=SegmentationCapture(module,tmp_path/'rgb_failure',lambda:18,profile=True,
                                 function_name='refine_candidate')
    try:
        with pytest.raises(ValueError,match='original RGB rejection'):
            module.refine_candidate(bgr,np.ones((4,5)),(1,2,3,4),np.eye(4),None,Config(),
                                    rgb_valid=valid,observation_arrival_retry=False)
        assert seen[0][0][0] is bgr and seen[0][1]['rgb_valid'] is valid
        bgr[:]=0;valid[:]=False
        observer.save_failure({'first_loss':{'reason':'constructed RGB failure'}})
        data=json.loads((tmp_path/'rgb_failure/capture.json').read_text())
        args,kwargs=load_record(data['records'][0])
        assert args[0].dtype==np.uint8 and args[0].sum()>0 and kwargs['rgb_valid'].all()
        assert kwargs['observation_arrival_retry'] is False
        assert data['original_function']=='alicia_grasp_modes.rgb_instance.refine_candidate'
        assert module.segment_with_support_fallback is segment
    finally:observer.close()
    assert module.refine_candidate is refine and gc.callbacks==callbacks
    assert (tmp_path/'rgb_refinement_timing/results.json').exists()
    assert not (tmp_path/'segmentation_timing').exists()


def test_capture_refuses_other_function_before_installation(tmp_path):
    import pytest
    module=SimpleNamespace(other=lambda:None)
    with pytest.raises(ValueError,match='unsupported original perception function'):
        SegmentationCapture(module,tmp_path/'bad',lambda:0,function_name='other')


def test_withheld_rgb_frame_preserves_real_rejection_without_inventing_loss(tmp_path):
    import json,pytest
    def refine(image):raise ValueError('rgb_instance_reaches_search_boundary')
    module=SimpleNamespace(refine_candidate=refine)
    observer=SegmentationCapture(module,tmp_path/'rgb_failure',lambda:101,
                                 function_name='refine_candidate')
    pixels=np.arange(60,dtype=np.uint8).reshape(4,5,3)
    try:
        with pytest.raises(ValueError,match='rgb_instance_reaches_search_boundary'):
            module.refine_candidate(pixels)
        status=dict(state='unavailable',detail='rgb_depth_refinement_rejected: rgb_instance_reaches_search_boundary',
                    color_stamp_ns=99)
        observer.save_failure(status)
        data=json.loads((tmp_path/'rgb_failure/capture.json').read_text())
        assert data['capture_trigger']=='withheld_rgb_frame'
        assert data['first_loss'] is None and 'first_loss' not in status
        assert data['detector_status']==status
        args,_=load_record(data['records'][0])
        assert np.array_equal(args[0],pixels)
        assert data['original_gates_changed'] is False
    finally:observer.close()


def test_withheld_status_cannot_capture_unrelated_or_cross_thread_exception(tmp_path):
    import pytest,threading
    def refine(*args):raise ValueError('actual RGB rejection')
    module=SimpleNamespace(refine_candidate=refine)
    observer=SegmentationCapture(module,tmp_path/'rgb_failure',lambda:101,
                                 function_name='refine_candidate')
    try:
        with pytest.raises(ValueError):module.refine_candidate(np.zeros((2,2,3)))
        for state,detail in [('ready','rgb_depth_refinement_rejected: actual RGB rejection'),
                             ('unavailable','rgb_depth_refinement_rejected: different rejection')]:
            observer.save_failure(dict(state=state,detail=detail))
        thread=threading.Thread(target=observer.save_failure,args=(dict(state='unavailable',
            detail='rgb_depth_refinement_rejected: actual RGB rejection'),))
        thread.start();thread.join()
        assert not (tmp_path/'rgb_failure').exists()
    finally:observer.close()
