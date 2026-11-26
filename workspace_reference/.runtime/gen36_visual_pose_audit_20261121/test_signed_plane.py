import copy
import math
from pathlib import Path
import sys
import json
import numpy as np
import pytest

from signed_plane_enclosure import clearance_enclosure
import bounded_joint_response_diagnostic as d
import bootstrap_mixed_geometry as candidate
from test_bootstrap_mixed_geometry import fixture

def value(fk,q,pts,n,offset):
    T=fk(q)
    return (pts@T[:3,:3].T+T[:3,3])@n+offset

@pytest.mark.parametrize('seed',range(8))
def test_full_ball_signed_enclosure_and_independent_derivatives(seed):
    fk,gr,q,g=fixture();rng=np.random.default_rng(seed)
    q[:6]=rng.uniform(np.maximum(fk.limits[:,0]+.1,-1),np.minimum(fk.limits[:,1]-.1,1))
    pts=rng.uniform(-.2,.2,(19,3));n=rng.normal(size=3);n/=np.linalg.norm(n)
    rho=math.radians(4.8);offset=.03
    p=clearance_enclosure(fk,q[:6],pts,n,offset,rho)
    h=1e-6
    J=np.column_stack([(value(fk,q[:6]+v,pts,n,offset)-value(fk,q[:6]-v,pts,n,offset))/(2*h) for v in np.eye(6)*h])
    np.testing.assert_allclose(J,p['jacobian_m_per_rad'],atol=5e-10,rtol=0)
    # All 64 signed equal-magnitude boundary combinations, axes, and interior.
    import itertools
    signs=np.array(list(itertools.product([-1,1],repeat=6)))
    random=rng.normal(size=(256,6));random/=np.abs(random).sum(axis=1)[:,None]
    deltas=np.vstack([signs/6,np.eye(6),-np.eye(6),random,random*.57])*rho
    for v in deltas:
        measured=value(fk,q[:6]+v,pts,n,offset)
        assert np.all(measured>=np.asarray(p['lower_per_corner_m']))
        linear=value(fk,q[:6],pts,n,offset)+J@v
        assert np.all(np.abs(measured-linear)<=np.asarray(p['second_order_allowance_m'])+1e-10)

@pytest.mark.parametrize('bad',['nan_q','nan_corner','normal_nonunit','nonrigid','duplicate_joint','axis_nonunit','radius_zero'])
def test_bad_inputs_rejected(bad):
    fk,gr,q,g=fixture();pts=np.array([[.1,0.,0.]]);n=np.array([0.,0.,1.]);rho=.05
    fk=copy.deepcopy(fk)
    if bad=='nan_q':q[0]=np.nan
    if bad=='nan_corner':pts[0,0]=np.nan
    if bad=='normal_nonunit':n*=2
    if bad=='nonrigid':fk.chain[0][0][0,0]*=2
    if bad=='duplicate_joint':
        j=next(k for k,(_,i,_) in enumerate(fk.chain) if i==1)
        t,i,a=fk.chain[j];fk.chain[j]=(t,0,a)
    if bad=='axis_nonunit':
        j=next(k for k,(_,i,_) in enumerate(fk.chain) if i==1)
        t,i,a=fk.chain[j];fk.chain[j]=(t,i,a*2)
    if bad=='radius_zero':rho=0
    with pytest.raises((ValueError,RuntimeError)):
        clearance_enclosure(fk,q[:6],pts,n,0.,rho)

def test_frozen_failure_repaired_without_reducing_4p8_domain():
    root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bounded_joint_response_20261122T043526Z_106061')
    r=json.loads((root/'bootstrap_presync_geometry.json').read_text())
    fk=d.SerialUrdfFk((root/'robot_description.urdf').read_text(),d.NAMES[:6])
    gr=d.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
    model=d.CAMERA.RuntimeColorModel(d.CAMERA.runtime_color_model_evidence(r['camera_parameters'],'camera_link',d.RGB))
    geo=dict(X=np.array(r['T_tool_camera']),Y=np.array(r['T_base_board']),model=model)
    q=np.array(r['accepted_positions_rad'])
    p=candidate.mixed_sync_geometry(fk,gr,q,geo,fk.limits[:,0],fk.limits[:,1],4.8)
    assert p['response_total_l1_bound_deg']==4.8
    assert .061 < p['minimum_plane_clearance_lower_bound_m'] < .063
    assert .026 < p['original_radial_lower_bound_m'] < .028
    assert p['minimum_full_board_edge_lower_bound_px']>=20
    assert not p['whole_arm_collision_certified']
    # Shift the measured board plane toward gripper to a genuine nominal
    # shortfall; no amount of tighter enclosure may allow this scene.
    n=geo['Y'][:3,2].copy()
    if n[2]<0:n=-n
    geo['Y'][:3,3]+=n*.05
    with pytest.raises(RuntimeError):
        candidate.mixed_sync_geometry(fk,gr,q,geo,fk.limits[:,0],fk.limits[:,1],4.8)

@pytest.mark.parametrize('radius',[2.,4.8])
def test_current_synthetic_fixture_keeps_original_all_axis_reservation(radius):
    from types import SimpleNamespace
    fk,gr,q,geo=fixture()
    obj=d.Diagnostic.__new__(d.Diagnostic)
    obj.args=SimpleNamespace(joint=5)
    obj.fk=fk;obj.gripper=gr;obj.lo=fk.limits[:,0];obj.hi=fk.limits[:,1]
    checked=[]
    def valid(request):
        checked.append(request.robot_state.joint_state.position)
        return SimpleNamespace(valid=True)
    obj.validity=valid
    details=d.Diagnostic.path(obj,q,q,geo,reserve_indices=range(6),reserve_degrees=radius)
    pts=np.array(checked)
    assert len(pts)==17*13
    np.testing.assert_allclose(pts[:,:6].min(0),q[:6]-math.radians(radius),atol=1e-14,rtol=0)
    np.testing.assert_allclose(pts[:,:6].max(0),q[:6]+math.radians(radius),atol=1e-14,rtol=0)
    assert np.all(pts[:,6]==q[6])
    assert details['minimum_plane_clearance_m']>=.04
    assert details['minimum_full_board_edge_px']>=20
