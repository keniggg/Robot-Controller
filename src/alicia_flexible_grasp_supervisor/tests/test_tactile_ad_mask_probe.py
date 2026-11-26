"""Configuration restoration tests for the tactile-only diagnostic."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('tactile_mask_probe_test', ROOT/'tools/tactile_ad_mask_probe.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class SDK:
    def __init__(self, mask=100):
        self._addr_ref = [2]
        self.mode = {1: 1, 2: 1}
        self.mask = {1: 0, 2: mask}
        self.writes = []
        self.config = self
        self.fail_after_zero_write = False
        self.fail_restore = False

    def get_pressure_value_type(self):
        return self.mode[self._addr_ref[0]]

    def get_ad_mask_value(self):
        return self.mask[self._addr_ref[0]]

    def set_pressure_value_type(self, v):
        self.writes.append(('mode', self._addr_ref[0], v))
        self.mode[self._addr_ref[0]] = v

    def set_ad_mask_value(self, v):
        self.writes.append(('mask', self._addr_ref[0], v))
        if v == 100 and self.fail_restore:
            raise IOError('restore write failed')
        self.mask[self._addr_ref[0]] = v
        if v == 0 and self.fail_after_zero_write:
            raise IOError('ack lost after write')


def test_comparison_restores_config_and_never_writes_other_side():
    sdk = SDK()
    phases, settled = [], []

    def observe(label, mask):
        assert sdk.mode[2] == 0 and sdk.mask[2] == mask
        phases.append(mask)
        sdk._addr_ref[0] = 1  # Dual-side reads finish on the other address.
        return dict(label=label)

    def settle():
        assert sdk._addr_ref[0] == 2
        settled.append((sdk.mode[2], sdk.mask[2]))

    r = module.compare_masks(sdk, observe, settle)
    assert r['probe_ok'] and r['restoration_verified']
    assert phases == [100, 0, 100]
    assert settled[-1] == (1, 100)  # Drain old ADC frames after restoring mN.
    assert sdk.mode == {1: 1, 2: 1} and sdk.mask == {1: 0, 2: 100}
    assert all(address == 2 for _, address, _ in sdk.writes)


def test_observation_interrupt_still_restores_settings():
    sdk = SDK()

    def observe(label, mask):
        if mask == 0:
            raise KeyboardInterrupt()
        return dict(label=label)

    r = module.compare_masks(sdk, observe, lambda: None)
    assert not r['probe_ok'] and 'KeyboardInterrupt' in r['probe_error']
    assert r['restoration_verified'] and sdk.mask[2] == 100 and sdk.mode[2] == 1


def test_lost_write_ack_does_not_skip_restoration():
    sdk = SDK()
    sdk.fail_after_zero_write = True
    r = module.compare_masks(sdk, lambda *_: {}, lambda: None)
    assert not r['probe_ok'] and r['restoration_verified']
    assert sdk.mask[2] == 100 and sdk.mode[2] == 1


def test_failed_restoration_is_reported_and_does_not_claim_ready():
    sdk = SDK()

    def observe(label, mask):
        if mask == 0:
            sdk.fail_restore = True
            raise RuntimeError('stop while mask is zero')
        return {}

    r = module.compare_masks(sdk, observe, lambda: None)
    assert not r['probe_ok'] and not r['restoration_verified']
    assert sdk.mask[2] == 0 and sdk.mode[2] == 1 and r['restore_errors']


def test_unexpected_original_mask_is_not_overwritten():
    sdk = SDK(mask=42)
    r = module.compare_masks(sdk, lambda *_: {}, lambda: None)
    assert not r['probe_ok'] and not sdk.writes
    assert sdk.mask[2] == 42 and sdk.mode[2] == 1


def test_restore_settling_failure_prevents_ready_claim():
    sdk = SDK()

    def settle():
        if sdk.mode[2] == 1:
            raise IOError('no fresh pressure frames after restore')

    r = module.compare_masks(sdk, lambda *_: {}, settle)
    assert r['probe_ok'] and not r['restoration_verified']
    assert sdk.mode[2] == 1 and sdk.mask[2] == 100
