"""Failure and interruption coverage for calibration-only mask restoration."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from alicia_flexible_grasp.tactile.calibration_mask import TemporaryAdMask


class SDK:
    def __init__(self):
        self._addr_ref = [1]
        self.config = self
        self.mask = {1: 0, 2: 100}
        self.writes = []
        self.zero_error = None
        self.restore_error = None
        self.bad_readback = False
        self.read_failure_on_restore = False

    def get_ad_mask_value(self):
        assert self._addr_ref == [2]
        if self.read_failure_on_restore and len(self.writes) > 1:
            raise IOError('restore readback lost')
        return 7 if self.bad_readback and self.mask[2] == 0 else self.mask[2]

    def set_ad_mask_value(self, value):
        self.writes.append((self._addr_ref[0], value))
        if value == 100 and self.restore_error:
            raise self.restore_error
        self.mask[self._addr_ref[0]] = value
        if value == 0 and self.zero_error:
            raise self.zero_error


def test_original_is_journaled_before_write_and_other_side_untouched():
    sdk = SDK()
    saved = []

    def journal(kind, state):
        if kind == 'ad_mask_prepared':
            assert not sdk.writes
            assert state['original'] == 100 and state['restore_pending']
        saved.append((kind, state))

    override = TemporaryAdMask(sdk, journal)
    state = override.apply(0, expected_original=100)
    assert state['current'] == 0 and state['restore_pending']
    sdk._addr_ref[0] = 1  # Pressure reads alternate addresses.
    assert override.restore()['restoration_verified']
    assert sdk.mask == {1: 0, 2: 100}
    assert sdk.writes == [(2, 0), (2, 100)]
    override.restore()
    assert len(sdk.writes) == 2
    assert saved[-1][1]['current'] == 100


@pytest.mark.parametrize('value', [-1, 65536, True, 0.0, '0'])
def test_invalid_override_never_writes(value):
    sdk = SDK()
    with pytest.raises(ValueError):
        TemporaryAdMask(sdk, lambda *_: None).apply(value)
    assert not sdk.writes


def test_unexpected_original_is_rejected_without_write():
    sdk = SDK()
    sdk.mask[2] = 42
    override = TemporaryAdMask(sdk, lambda *_: None)
    with pytest.raises(ValueError, match='Original'):
        override.apply(0, expected_original=100)
    override.restore()
    assert not sdk.writes


def test_failed_intent_journal_prevents_any_device_write():
    sdk = SDK()

    def failed_journal(*_):
        raise OSError('storage disappeared')

    override = TemporaryAdMask(sdk, failed_journal)
    with pytest.raises(OSError):
        override.apply(0)
    override.restore()
    assert not sdk.writes


@pytest.mark.parametrize('error', [IOError('ack lost after write'), KeyboardInterrupt()])
def test_interrupted_apply_restores_even_if_ack_was_lost(error):
    sdk = SDK()
    sdk.zero_error = error
    override = TemporaryAdMask(sdk, lambda *_: None)
    with pytest.raises(type(error)):
        override.apply(0)
    assert sdk.mask[2] == 100 and override.snapshot()['restoration_verified']


def test_mismatched_override_readback_restores_before_raising():
    sdk = SDK()
    sdk.bad_readback = True
    override = TemporaryAdMask(sdk, lambda *_: None)
    with pytest.raises(RuntimeError, match='readback'):
        override.apply(0)
    assert sdk.mask[2] == 100 and override.snapshot()['restoration_verified']


def test_failed_restore_is_pending_and_can_be_retried():
    sdk = SDK()
    override = TemporaryAdMask(sdk, lambda *_: None)
    override.apply(0)
    sdk.restore_error = IOError('write failed')
    with pytest.raises(RuntimeError, match='restoration not verified'):
        override.restore()
    assert override.snapshot()['restore_pending']
    sdk.restore_error = None
    assert override.restore()['restoration_verified']


def test_unknown_restoration_readback_does_not_claim_verified():
    sdk = SDK()
    override = TemporaryAdMask(sdk, lambda *_: None)
    override.apply(0)
    sdk.read_failure_on_restore = True
    with pytest.raises(RuntimeError):
        override.restore()
    assert sdk.mask[2] == 100 and not override.snapshot()['restoration_verified']


def test_storage_failure_after_apply_cannot_prevent_hardware_restore():
    sdk = SDK()

    def journal(kind, _state):
        if kind != 'ad_mask_prepared':
            raise OSError('disk identity changed')

    override = TemporaryAdMask(sdk, journal)
    with pytest.raises(OSError):
        override.apply(0)
    state = override.snapshot()
    assert sdk.mask[2] == 100 and state['restoration_verified']
    assert 'restore_journal_error' in state


def test_already_zero_retains_original_without_unnecessary_write():
    sdk = SDK()
    sdk.mask[2] = 0
    override = TemporaryAdMask(sdk, lambda *_: None)
    assert override.apply(0)['restoration_verified']
    override.restore()
    assert not sdk.writes


def test_restoration_write_ack_loss_is_verified_by_readback():
    sdk = SDK()
    override = TemporaryAdMask(sdk, lambda *_: None)
    override.apply(0)
    original_write = sdk.set_ad_mask_value

    def lost_ack(value):
        original_write(value)
        raise IOError('ack lost after restore')

    sdk.set_ad_mask_value = lost_ack
    assert override.restore()['restoration_verified']
    assert sdk.mask[2] == 100
