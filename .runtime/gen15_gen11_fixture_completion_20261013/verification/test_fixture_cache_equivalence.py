"""Offline proof for the manual GEN11 phase fixture; no admission substitutes."""
import pytest

from test_gen11_contact_compute_admission_independent import (
    at, audit, computed, context, task_module)


def test_manual_fixture_caches_equal_real_setter_for_same_wire(monkeypatch):
    c = context(monkeypatch)
    actual = task_module.ModeAwareGraspTaskNode.__new__(task_module.ModeAwareGraspTaskNode)
    actual._near_field_active = False
    actual._near_field_phase_id = c.phase.phase_id-1
    monkeypatch.setattr(task_module.rospy.Time, 'now',
                        staticmethod(lambda: at(c.phase.header.stamp.to_nsec())))
    actual._set_near_field_active(True, force=True, budget_sec=60.,
                                 absolute_deadline_ns=c.phase.deadline.to_nsec())
    phase = actual._published_near_field_phase
    assert phase.header.stamp == c.phase.header.stamp
    assert phase.deadline == c.phase.deadline
    assert phase.phase_id == c.phase.phase_id and phase.active == c.phase.active
    for suffix in ('started_ns', 'deadline_ns', 'started_sec', 'deadline_sec'):
        name = '_near_field_phase_' + suffix
        assert getattr(c.task, name) == getattr(actual, name)


@pytest.mark.parametrize('field', ['_near_field_phase_started_ns', '_near_field_phase_deadline_ns'])
@pytest.mark.parametrize('mutation', ['missing', -1, 1])
def test_manual_fixture_cannot_bypass_missing_or_changed_cache(monkeypatch, tmp_path, field, mutation):
    c = computed(context(monkeypatch))
    report = audit(c, tmp_path)
    assert c.task._observe_return_report(c.contact, observed_contact=True) == report
    before = getattr(c.task, field)
    if mutation == 'missing':
        delattr(c.task, field)
    else:
        setattr(c.task, field, before + mutation)
    with pytest.raises(ValueError, match='OBSERVE_RETURN_CONTACT_PHASE_CHANGED'):
        c.task._observe_return_report(c.contact, observed_contact=True)
