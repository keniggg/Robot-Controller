"""Pure arithmetic contracts; no physics, no relaxed validators."""
import numpy as np
import pytest
from simulation_validation.exact_bound_cache import exact_derivative_bound_cache
from alicia_flexible_grasp.robot import observation_tracking_contract as source


def test_cache_preserves_every_bound_and_rejects_input_aliasing():
    original=source._polynomial_bounds
    rng=np.random.default_rng(20261106)
    inputs=[np.zeros((6,4)),np.zeros((6,5)),rng.normal(size=(6,5))]
    with exact_derivative_bound_cache() as stats:
        for power in inputs:
            for lo,hi in [(0.,1.),(.5,.75),(0.,.0625)]:
                expected=original(power,lo,hi)
                for _ in range(2):
                    actual=source._polynomial_bounds(power,lo,hi)
                    assert all(np.array_equal(a,b) for a,b in zip(expected,actual))
                    actual[0][:]=999  # Callers must not corrupt cached bounds.
        power=inputs[-1];power[0,0]+=1
        actual=source._polynomial_bounds(power,0.,1.)
        assert all(np.array_equal(a,b) for a,b in zip(original(power,0.,1.),actual))
    assert source._polynomial_bounds is original and stats['hits']==9 and stats['misses']==10


def test_original_function_restored_on_rejection():
    original=source._polynomial_bounds
    with pytest.raises(ValueError):
        with exact_derivative_bound_cache():raise ValueError('source gate rejection')
    assert source._polynomial_bounds is original


def test_finite_cache_evicts_without_changing_bound_or_input():
    original=source._polynomial_bounds
    inputs=[np.full((6,4),float(i)) for i in range(3)]
    with exact_derivative_bound_cache(capacity=2) as stats:
        for power in inputs+[inputs[0],inputs[0]]:
            before=power.copy();actual=source._polynomial_bounds(power,.125,.5)
            assert np.array_equal(power,before)
            assert all(np.array_equal(a,b) for a,b in zip(original(power,.125,.5),actual))
    assert stats['peak_entries']==2 and stats['misses']==4 and stats['hits']==1


@pytest.mark.parametrize('capacity',[0,65537,True,2.5])
def test_unbounded_or_invalid_cache_rejected(capacity):
    with pytest.raises(ValueError,match='bounded'):
        with exact_derivative_bound_cache(capacity=capacity):pass


@pytest.mark.parametrize('mode',['linear','cubic','quintic'])
def test_prewarm_original_batch_is_exact_and_original_validation_executes(mode,monkeypatch):
    from genpy import Duration
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from simulation_validation.trajectory_component import hold_point
    rng=np.random.default_rng(20261106)
    plan=RobotTrajectory();plan.joint_trajectory.joint_names=['Joint%d'%i for i in range(1,7)]
    for i in range(97):
        p=JointTrajectoryPoint(positions=rng.normal(size=6).tolist(),time_from_start=Duration(i,0))
        if mode in ('cubic','quintic'):p.velocities=rng.normal(size=6).tolist()
        if mode=='quintic':p.accelerations=rng.normal(size=6).tolist()
        plan.joint_trajectory.points.append(p)
    hold=hold_point(np.zeros(6));expected=source.command_derivative_bounds(plan,hold)
    original_bounds=source._polynomial_bounds;original_derivatives=source.command_derivative_bounds
    calls=[]
    def validator(p,h):
        calls.append('original_derivative_validator')
        return original_derivatives(p,h)
    monkeypatch.setattr(source,'command_derivative_bounds',validator)
    with exact_derivative_bound_cache(prewarm=True) as stats:
        def checked_bounds(power,lo,hi):
            actual=wrapped(power,lo,hi);reference=original_bounds(power,lo,hi)
            assert all(np.array_equal(a,b) for a,b in zip(actual,reference))
            return actual
        wrapped=source._polynomial_bounds
        source._polynomial_bounds=checked_bounds
        assert source.command_derivative_bounds(plan,hold)==expected
        assert source.command_derivative_bounds(plan,hold)==expected
        assert stats['precomputed_entries']>0 and stats['misses']==0
    assert len(calls)==2 and source.command_derivative_bounds is validator


def test_prewarm_does_not_accept_invalid_time():
    from moveit_msgs.msg import RobotTrajectory
    from simulation_validation.trajectory_component import hold_point
    plan=RobotTrajectory();plan.joint_trajectory.joint_names=['Joint%d'%i for i in range(1,7)]
    plan.joint_trajectory.points=[hold_point([0.]*6),hold_point([.01]*6)]
    with exact_derivative_bound_cache(prewarm=True):
        with pytest.raises(ValueError,match='timing'):
            source.command_derivative_bounds(plan,hold_point([0.]*6))
