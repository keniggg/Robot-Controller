"""Mock clock contracts; no physical stepping or Windows render acceptance."""
import pytest

from simulation_validation.display_relay import display_freshness


@pytest.mark.parametrize('mode,producer,mtime,expected_active,expected_age,clock', [
    ('static_model_inspection', 900_000_000_000, 1, False, None,
     'static_snapshot_not_freshness_scored'),
    ('live_mj_step', 900_000_000_000, 1, False, None, 'producer_clock_not_comparable'),
    # The new boot counter reaches the old producer timestamp hours later.
    ('live_mj_step', 99_900_000_000, 1, False, .1, 'monotonic_age_with_file_age_check'),
    ('live_mj_step', 99_900_000_000, 999_900_000_000, True, .1,
     'monotonic_age_with_file_age_check'),
    ('finished_mj_step', 99_900_000_000, 999_900_000_000, False, .1,
     'monotonic_age_with_file_age_check'),
    ('live_mj_step', 99_900_000_000, 1_001_000_000_000, False, .1,
     'monotonic_age_with_file_age_check'),
    ('live_mj_step', None, 999_900_000_000, False, None, 'producer_clock_not_comparable'),
    ('live_mj_step', -1, 999_900_000_000, False, None, 'producer_clock_not_comparable'),
    ('live_mj_step', 97_000_000_000, 999_900_000_000, False, 3.,
     'monotonic_age_with_file_age_check'),
])
def test_reboot_and_static_states_cannot_become_false_live(
        mode, producer, mtime, expected_active, expected_age, clock):
    state = dict(mode=mode, producer_monotonic_ns=producer, sequence=0, cycle=0)
    before = dict(state)
    result = display_freshness(state, now_monotonic_ns=100_000_000_000,
                               now_wall_ns=1_000_000_000_000, state_mtime_ns=mtime)
    assert result['physics_active'] is expected_active
    assert result['state_age_sec'] == expected_age
    assert result['state_clock_status'] == clock
    assert state == before
