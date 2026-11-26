"""Constructed numerical operator tests, not physics or GPU equivalence."""
from pathlib import Path
import pytest


@pytest.fixture(scope='module')
def runtime():
    from simulation_validation.isolated_graspnet import setup_tensor_runtime,VENDOR
    from simulation_validation.cpu_pointnet_ops import PointNetCPU
    torch,np=setup_tensor_runtime(1)
    return PointNetCPU(VENDOR/'cpu_pointnet_ops.so'),torch,np


def test_ball_boundaries_padding_and_empty(runtime):
    ops,t,np=runtime
    xyz=t.tensor([[[0.,0.,0.],[1.,0.,0.],[.5,0.,0.],[2.,0.,0.]]])
    centers=t.tensor([[[0.,0.,0.],[9.,9.,9.]]])
    assert ops.ball_query(centers,xyz,1.,4).tolist()==[[[0,2,0,0],[0,0,0,0]]]


def test_cylinder_rotation_and_strict_edges(runtime):
    ops,t,np=runtime
    xyz=t.tensor([[[0.,.2,0.],[.2,0.,0.],[0.,1.,0.],[0.,0.,0.],[0.,-.5,0.]]])
    c=t.zeros((1,1,3));rot=t.tensor([[[0.,-1.,0.,1.,0.,0.,0.,0.,1.]]])
    assert ops.cylinder_query(c,xyz,rot,.1,-.5,1.,4).tolist()==[[[0,3,0,0]]]


def test_three_nn_matches_independent_distance_sort(runtime):
    ops,t,np=runtime
    rng=np.random.default_rng(19)
    a=t.from_numpy(rng.normal(size=(2,7,3)).astype('float32'))
    b=t.from_numpy(rng.normal(size=(2,11,3)).astype('float32'))
    distance,index=ops.three_nn(a,b)
    d=((a.numpy()[:,:,None,:]-b.numpy()[:,None,:,:])**2).sum(-1)
    expected=np.argsort(d,axis=-1,kind='stable')[...,:3]
    assert np.array_equal(index.numpy(),expected)
    assert np.allclose(distance.numpy(),np.take_along_axis(d,expected,axis=-1),rtol=1e-6,atol=1e-7)


def test_gather_group_interpolation_values(runtime):
    ops,t,np=runtime
    features=t.tensor([[[1.,4.,7.,10.],[2.,5.,8.,11.]]])
    idx=t.tensor([[[0,2,3],[1,2,0]]],dtype=t.int32)
    assert ops.group_points(features,idx).tolist()==[[[ [1.,7.,10.],[4.,7.,1.]],[[2.,8.,11.],[5.,8.,2.]]]]
    weight=t.tensor([[[.5,.25,.25],[.2,.3,.5]]])
    result=ops.three_interpolate(features,idx,weight)
    assert t.allclose(result,t.tensor([[[4.75,3.4],[5.75,4.4]]]))


def test_fps_preserves_origin_rejection_and_sample_sequence(runtime):
    ops,t,np=runtime
    xyz=t.tensor([[[0.,0.,0.],[1.,0.,0.],[3.,0.,0.],[2.,0.,0.]]])
    assert ops.furthest_point_sampling(xyz,4).tolist()==[[0,2,1,3]]


@pytest.mark.parametrize('invalid',['nan','wrong_dtype','bad_index','noncontiguous','excess_samples'])
def test_invalid_native_inputs_rejected(runtime,invalid):
    ops,t,np=runtime
    xyz=t.ones((1,4,3))
    with pytest.raises(ValueError):
        if invalid=='nan':xyz[0,0,0]=float('nan');ops.furthest_point_sampling(xyz,2)
        elif invalid=='wrong_dtype':ops.furthest_point_sampling(xyz.double(),2)
        elif invalid=='bad_index':ops.group_points(t.ones((1,2,4)),t.tensor([[[4]]],dtype=t.int32))
        elif invalid=='noncontiguous':ops.furthest_point_sampling(xyz.transpose(1,2),2)
        else:ops.furthest_point_sampling(xyz,5)
