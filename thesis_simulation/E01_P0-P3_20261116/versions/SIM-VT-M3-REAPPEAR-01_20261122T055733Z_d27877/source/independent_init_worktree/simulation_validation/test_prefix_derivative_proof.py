from copy import deepcopy
from types import SimpleNamespace as NS
import numpy as np
import pytest

from simulation_validation.prefix_derivative_proof import derivative_bounds,prefix_function
from alicia_flexible_grasp.robot.actuation_bootstrap import bounded_observation_prefix,_bounds


def plan(start,goal,*,reverse=False):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from genpy import Duration
    p=RobotTrajectory();p.joint_trajectory.joint_names=['Joint%d'%i for i in range(1,7)]
    for q,seconds in [(start,0),(goal,4)]:
        point=JointTrajectoryPoint(positions=list(q),velocities=[0.]*6,accelerations=[0.]*6,
            time_from_start=Duration(seconds));p.joint_trajectory.points.append(point)
    if reverse:p.joint_trajectory.points[0].velocities[0]=-.001
    return p


def test_original_prefix_code_position_clipping_and_global_proof_are_unchanged():
    p=plan([0.]*6,[1.,.5,.2,0.,0.,0.]);before=deepcopy(p)
    adapted=prefix_function()
    assert adapted.__code__ is bounded_observation_prefix.__code__
    assert adapted.__globals__['_inside'] is bounded_observation_prefix.__globals__['_inside']
    assert bounded_observation_prefix.__globals__['_bounds'] is _bounds
    with pytest.raises(ValueError,match='reverses') as original:
        bounded_observation_prefix(p)
    tb=original.value.__traceback__;endpoint=None
    while tb:
        if tb.tb_frame.f_code.co_name=='bounded_observation_prefix':
            endpoint=tb.tb_frame.f_locals['endpoint'].tolist()
        tb=tb.tb_next
    result=adapted(p)
    assert result.joint_trajectory.points[-1].positions==endpoint
    assert p==before
    assert result.joint_trajectory.points[-1].positions[0]==pytest.approx(.025,abs=2e-10)


@pytest.mark.parametrize('sign,scale',[(1.,.1),(-1.,.4),(1.,2.),(-1.,1.5)])
def test_monotone_mixed_direction_quintics_keep_original_endpoint_bound(sign,scale):
    start=np.array([.1,-.5,.3,-.2,.1,.7]);goal=start+sign*scale*np.array([1.,-.6,.8,.1,-.4,.2])
    result=prefix_function()(plan(start,goal));end=np.array(result.joint_trajectory.points[-1].positions)
    assert np.max(np.abs(end-start))<=.025
    assert np.any(np.abs(end-start)>=.023)
    assert np.all((end-start)*(goal-start)>=0.)


def test_actual_reverse_remains_rejected_by_original_unchanged_predicate():
    p=plan([0.]*6,[.024,.012,0.,0.,0.,0.],reverse=True)
    for fn in [bounded_observation_prefix,prefix_function()]:
        with pytest.raises(ValueError,match='reverses a joint'):fn(p)


@pytest.mark.parametrize('bound',[.019,.03,float('nan')])
def test_original_motion_limits_are_not_relaxed(bound):
    with pytest.raises(ValueError):prefix_function()(plan([0.]*6,[.2]*6),bound)


@pytest.mark.parametrize('end',[.01,.11867332730953706,.5,1.])
def test_exact_enclosure_contains_continuous_nonnegative_and_negative_polynomials(end):
    # t^2(1-t)^2 and its negative have known sign and extrema on [0,1].
    p=np.array([[0.,0.,1.,-2.,1.],[0.,0.,-1.,2.,-1.]],dtype=np.float64)
    low,high=derivative_bounds(p,end)
    values=np.array([p@np.power(t,np.arange(5)) for t in np.linspace(0.,end,1001)])
    assert np.all(values>=low) and np.all(values<=high)
    assert low[0]>-1e-12 and high[1]<1e-12
    if end>=.5:assert high[0]>=.0625 and low[1]<=-.0625


def test_unsupported_degree_keeps_source_conservative_bound():
    p=np.array([[0.,1.,-2.,1.]])
    expected=_bounds(p,.5);actual=derivative_bounds(p,.5)
    assert all(np.array_equal(a,b) for a,b in zip(expected,actual))


def test_nonfinite_coefficients_never_become_direction_authority():
    p=np.zeros((6,5));p[0,2]=float('nan')
    with pytest.raises(ValueError):derivative_bounds(p,.5)
