from copy import deepcopy
import numpy as np
import pytest
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from simulation_validation.fk_request_cache import RequestFkCache


def model(length=.1,axis='0 0 1'):
    return ('<robot name="cache_test"><link name="base_link"/><link name="middle"/><link name="tool0"/>'
      '<joint name="a" type="revolute"><parent link="base_link"/><child link="middle"/>'
      '<origin xyz="0 0 .1" rpy=".1 0 .2"/><axis xyz="'+axis+'"/><limit lower="-2" upper="2"/></joint>'
      '<joint name="b" type="revolute"><parent link="middle"/><child link="tool0"/>'
      '<origin xyz="'+str(length)+' 0 0" rpy="0 .1 0"/><axis xyz="0 1 0"/>'
      '<limit lower="-1" upper="1"/></joint></robot>')


@pytest.mark.parametrize('length,axis',[(.1,'0 0 1'),(.2,'1 0 0'),(.03,'0 1 1')])
@pytest.mark.parametrize('q',[[0.,0.],[.4,-.7],[-2.,1.],[2.,-1.]])
def test_every_fk_value_matches_source_across_models_and_joint_limits(length,axis,q):
    source=SerialUrdfFk(model(length,axis),['a','b']);cached=RequestFkCache(source)
    expected=source(q)
    assert np.array_equal(cached(q),expected)
    assert np.array_equal(deepcopy(cached)(q),expected)
    assert cached.statistics()['hits']==1 and cached.statistics()['misses']==1
    assert cached.finger_cad_model is source.finger_cad_model  # Unsupported CAD remains unsupported.


@pytest.mark.parametrize('q',[[2.000001,0.],[0.,1.000001],[],[0.],[[0.,0.]],
    [float('nan'),0.],[float('inf'),0.]])
def test_original_rejection_type_and_reason_retained_even_after_cache_hits(q):
    source=SerialUrdfFk(model(),['a','b']);cached=RequestFkCache(source)
    cached([0.,0.]);cached([0.,0.])
    with pytest.raises(ValueError) as original:source(q)
    with pytest.raises(type(original.value)) as result:cached(q)
    assert str(result.value)==str(original.value)


def test_returned_values_are_detached_and_model_arrays_cannot_be_unfrozen():
    source=SerialUrdfFk(model(),['a','b']);cached=RequestFkCache(source)
    first=cached([.1,.2]);first[:]=99.
    assert np.array_equal(cached([.1,.2]),source([.1,.2]))
    for value in [cached.limits,cached.chain[0][0],cached.chain[0][2]]:
        with pytest.raises(ValueError):value.setflags(write=True)
    with pytest.raises(AttributeError):cached.names=('other',)


def test_capacity_is_bounded_and_new_requests_share_no_cache():
    source=SerialUrdfFk(model(),['a','b']);a=RequestFkCache(source,capacity=2)
    for q in [[0.,0.],[.1,0.],[.2,0.],[0.,0.]]:a(q)
    assert a.statistics()['entries']==2 and a.statistics()['misses']==4
    b=RequestFkCache(source);assert b.statistics()['entries']==0
    assert np.array_equal(a([.2,.1]),b([.2,.1]))
