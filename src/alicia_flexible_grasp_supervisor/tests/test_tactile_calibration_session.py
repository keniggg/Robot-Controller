"""Force candidates must preserve units, provenance and validation boundaries."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from alicia_flexible_grasp.tactile.calibration_session import (
    CalibrationEvidence, summarize_capture, validate_values,
)


def summary(total, noise=0.01):
    return dict(samples=100, total_mean=total, total_std=noise, saturated=False)


@pytest.mark.parametrize('values', [[0]*59, [0]*61, [float('nan')]*60, [float('inf')]*60])
def test_invalid_sensor_arrays_rejected(values):
    with pytest.raises(ValueError):
        validate_values(values)


def test_interrupted_sparse_or_stale_capture_rejected():
    good = [(i/20, [i % 3]*60) for i in range(101)]
    assert summarize_capture(good, 5, 20)['samples'] == 101
    for frames in (good[:10], good[::2], good[:40] + [(t+1, v) for t, v in good[40:]]):
        with pytest.raises(ValueError):
            summarize_capture(frames, 5, 20)


@pytest.mark.parametrize('side,mode', [('left', 0), ('left', 1), ('right', 0), ('right', 1)])
def test_fixture_scoped_gain_with_independent_validation(side, mode):
    e = CalibrationEvidence()
    e.add(side, mode, summary(100), 'baseline')
    for mass in (5, 10, 20):
        e.add(side, mode, summary(100+mass*2), 'train', mass, 'fixture-A')
    e.add(side, mode, summary(116), 'validation', 8, 'fixture-A')
    result = e.fit(side, mode)
    assert result['gain_mn_per_unit'] == pytest.approx(9.80665/2)
    assert result['validation'][0]['error_mn'] == pytest.approx(0)
    assert result['independent_validation_loads'] == 1
    assert result['state'] == 'candidate_not_applied'
    assert result['production_applied'] is False
    assert result['firmware_written'] is False
    assert result['validation_status'] != 'passed'
    e.add(side, mode, summary(110), 'baseline')
    with pytest.raises(ValueError):
        e.fit(side, mode)


def test_left_right_and_adc_mn_are_isolated():
    e = CalibrationEvidence()
    e.add('left', 0, summary(0), 'baseline')
    for side, mode in [('right', 0), ('left', 1)]:
        with pytest.raises(ValueError):
            e.add(side, mode, summary(100), 'train', 10, 'fixture')


@pytest.mark.parametrize('signals,noise', [([10, -20, 30], .01), ([10, 30, 20], .01), ([.01, .02, .03], 1)])
def test_unphysical_or_noise_dominated_response_rejected(signals, noise):
    e = CalibrationEvidence()
    e.add('left', 0, summary(100, noise), 'baseline')
    for mass, signal in zip((5, 10, 20), signals):
        e.add('left', 0, summary(100+signal, noise), 'train', mass, 'fixture')
    with pytest.raises(ValueError):
        e.fit('left', 0)


def test_insufficient_loads_saturation_and_missing_fixture_rejected():
    e = CalibrationEvidence()
    e.add('right', 1, summary(0), 'baseline')
    for fixture, mass in [('', 5), ('fixture', float('nan')), ('fixture', -1)]:
        with pytest.raises(ValueError):
            e.add('right', 1, summary(10), 'train', mass, fixture)
    saturated = dict(summary(100), saturated=True)
    with pytest.raises(ValueError):
        e.add('right', 1, saturated, 'train', 5, 'fixture')
    e.add('right', 1, summary(10), 'train', 5, 'fixture')
    with pytest.raises(ValueError):
        e.fit('right', 1)


@pytest.mark.parametrize('scale_n,key', [(1, 'n'), (.001, 'mn')])
def test_unit_comparison_uses_unfitted_net_sum_for_the_selected_skin(scale_n, key):
    e = CalibrationEvidence()
    baseline = e.add('left', 1, summary(60), 'baseline', fixture='plate')
    e.add('right', 1, summary(100), 'baseline', fixture='other plate')
    for mass in (50, 150):
        signal = mass * .00980665 / scale_n
        e.add('left', 1, summary(60 + signal), 'validation', mass, 'plate')
    result = e.compare_units('left', 1)
    assert result['baseline_id'] == baseline['id'] and len(result['loads']) == 2
    assert abs(result['mean_abs_relative_error_if_%s_pct' % key]) < 1e-10
    assert result['scope'] == 'baseline_subtracted_sum_of_60_channels'
    with pytest.raises(ValueError):
        e.compare_units('left', 0)
    with pytest.raises(ValueError):
        e.compare_units('right', 1)


@pytest.mark.parametrize('fixture,reading', [('different plate', 120), ('plate', 60.001)])
def test_unit_comparison_rejects_mixed_fixtures_or_noise(fixture, reading):
    e = CalibrationEvidence()
    e.add('right', 1, summary(60), 'baseline', fixture='plate')
    e.add('right', 1, summary(100), 'validation', 50, 'plate')
    e.add('right', 1, summary(reading), 'validation', 150, fixture)
    with pytest.raises(ValueError):
        e.compare_units('right', 1)
