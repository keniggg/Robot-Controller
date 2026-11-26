"""Actual complete caller validity handoff; no face/grasp acceptance claim."""
import numpy as np
import pytest
from test_locked_rgb_hold import locked,module
from test_measured_face_source_binding import request_for
from test_observation_measurement_unknown import send,ack

def snapshot(hold):
    arrays=[hold['bgr'],hold['mask']]
    source=hold['measured_face_source']
    arrays += [source.raw_depth,source.intrinsics,source.transform,source.plane]
    return [(value,value.dtype.str,value.shape,value.strides,value.flags.writeable,value.tobytes()) for value in arrays]

def unchanged(before):
    for value,dtype,shape,strides,writeable,raw in before:
        assert (value.dtype.str,value.shape,value.strides,value.flags.writeable,value.tobytes())==(dtype,shape,strides,writeable,raw)

def test_actual_caller_none_builds_explicit_bool_domain_shared_by_both_callees(monkeypatch):
    node,clock,_,_,params=locked(monkeypatch)
    hold=node._locked_rgb_hold_reference;before=snapshot(hold)
    assert hold['image_shape']==hold['bgr'].shape[:2] and len(hold['image_shape'])==2
    assert module.rectification_rgb_valid_mask(params['/camera'],hold['image_shape']) is None
    seen=[];constructor=module.FrozenObservationAppearance;original_init=constructor.__init__
    def freeze(source,bgr,mask,valid,**kwargs):
        assert source is hold['measured_face_source'] and bgr is hold['bgr'] and mask is hold['mask']
        assert valid.shape==hold['image_shape'] and valid.dtype==np.bool_ and valid.all()
        kwargs['check_current']()
        seen.append(('freeze',valid))
        # Test the caller/callee handoff; this constructed optional failure is
        # not an assertion that real source-local face extraction succeeded.
        raise module.MeasuredFaceUnavailable('explicit_caller_contract_fixture_only')
    def appearance(self,bgr,mask,valid,*args,**kwargs):
        seen.append(('appearance',valid))
        return original_init(self,bgr,mask,valid,*args,**kwargs)
    monkeypatch.setattr(module,'freeze_measured_face',freeze)
    monkeypatch.setattr(constructor,'__init__',appearance)
    send(node,request_for(node,clock,params))
    assert [stage for stage,_ in seen]==['freeze','appearance']
    assert seen[0][1] is seen[1][1]
    assert ack(node)['accepted'] and not ack(node)['qualified'] and ack(node)['source_stamps_ns']==[]
    assert node._observation_measurement['confirmation'].appearance_reference.measured_face is None
    unchanged(before)

@pytest.mark.parametrize('invalid_kind',['false_inside_whole','wrong_shape','uint8','float64'])
def test_actual_caller_preserves_explicit_invalid_domain_and_original_rejection(monkeypatch,invalid_kind):
    node,clock,_,_,params=locked(monkeypatch)
    hold=node._locked_rgb_hold_reference;before=snapshot(hold)
    valid=np.ones(hold['image_shape'],bool)
    if invalid_kind=='false_inside_whole':
        y,x=np.argwhere(hold['mask']>0)[0];valid[y,x]=False
    elif invalid_kind=='wrong_shape':valid=valid[:-1]
    elif invalid_kind=='uint8':valid=valid.astype(np.uint8)
    else:valid=valid.astype(np.float64)
    valid_before=(valid.dtype.str,valid.shape,valid.strides,valid.flags.writeable,valid.tobytes())
    monkeypatch.setattr(module,'rectification_rgb_valid_mask',lambda *_:valid)
    real_freeze=module.freeze_measured_face;constructor=module.FrozenObservationAppearance;original_init=constructor.__init__
    seen=[];failures=[]
    def freeze(*args,**kwargs):
        assert args[3] is valid;seen.append(('freeze',args[3]))
        try:return real_freeze(*args,**kwargs)
        except module.MeasuredFaceUnavailable as exc:
            failures.append(exc);raise
    def appearance(self,bgr,mask,current,*args,**kwargs):
        assert current is valid;seen.append(('appearance',current))
        return original_init(self,bgr,mask,current,*args,**kwargs)
    monkeypatch.setattr(module,'freeze_measured_face',freeze)
    monkeypatch.setattr(constructor,'__init__',appearance)
    send(node,request_for(node,clock,params))
    assert [stage for stage,_ in seen]==['freeze','appearance']
    assert seen[0][1] is seen[1][1] is valid
    assert len(failures)==1 and str(failures[0])=='measured_face_source_inputs_invalid'
    assert not ack(node)['accepted'] and ack(node)['source_stamps_ns']==[]
    assert getattr(node,'_observation_measurement',None) is None
    assert (valid.dtype.str,valid.shape,valid.strides,valid.flags.writeable,valid.tobytes())==valid_before
    unchanged(before)
