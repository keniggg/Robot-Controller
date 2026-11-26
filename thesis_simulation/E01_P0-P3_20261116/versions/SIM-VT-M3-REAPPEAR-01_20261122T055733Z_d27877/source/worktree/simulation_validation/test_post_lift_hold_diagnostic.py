"""Constructed scope checks; these do not constitute physical hold evidence."""
import sys
import pytest
from simulation_validation.post_lift_hold_diagnostic import hold_after_lift, main


@pytest.mark.parametrize('result', [{'lift_success': False, 'failure_code': 'MUJOCO_CONTACT_FAILED'}, {}])
def test_original_rejection_is_returned_without_any_hold(result):
    calls = []
    def original(*args):
        calls.append(args)
        return result
    sentinel = object()
    assert hold_after_lift(original)(sentinel, 'settled', 400) is result
    assert calls == [(sentinel, 'settled', 400)]


@pytest.mark.parametrize('operation', ['qualify', 'seal'])
def test_no_qualification_entry(monkeypatch, operation):
    monkeypatch.setenv('INTEGRATED_SANDBOX', '1')
    monkeypatch.setattr(sys, 'argv', ['hold', operation])
    with pytest.raises(ValueError, match='diagnostic only'):
        main()
