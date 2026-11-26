"""Temporary, journaled AD-mask override for the exclusive calibration owner."""


class TemporaryAdMask:
    def __init__(self, sdk, journal):
        self.sdk, self.journal = sdk, journal
        self.state = dict(address=2, original=None, requested=None, current=None,
                          write_attempted=False, restore_pending=False,
                          restoration_verified=False)

    def snapshot(self):
        return dict(self.state)

    @staticmethod
    def _validate(value):
        if type(value) is not int or not 0 <= value <= 65535:
            raise ValueError('AD mask must be an integer in 0..65535')

    def apply(self, value, expected_original=None):
        self._validate(value)
        if expected_original is not None:
            self._validate(expected_original)
        if self.state['original'] is not None:
            raise RuntimeError('AD mask override already initialized')
        self.sdk._addr_ref[0] = 2
        original = self.sdk.config.get_ad_mask_value()
        self._validate(original)
        self.state.update(original=original, current=original, requested=value)
        if expected_original is not None and original != expected_original:
            raise ValueError('Original AD mask differs from expected value; no writes')
        changed = original != value
        prepared = dict(self.state, write_attempted=changed, restore_pending=changed)
        # Save and verify restoration intent before any configuration write.
        self.journal('ad_mask_prepared', prepared)
        self.state.update(prepared)
        try:
            if changed:
                self.sdk.config.set_ad_mask_value(value)
                actual = self.sdk.config.get_ad_mask_value()
                self.state['current'] = actual
                if actual != value:
                    raise RuntimeError('Temporary AD mask readback differs')
            else:
                self.state['restoration_verified'] = True
            self.journal('ad_mask_applied', self.snapshot())
        except BaseException as exc:
            self.state['apply_error'] = repr(exc)
            try:
                self.restore()
            except BaseException as restore_exc:
                self.state['restore_error'] = repr(restore_exc)
            raise
        return self.snapshot()

    def restore(self):
        if not self.state['restore_pending']:
            return self.snapshot()
        self.sdk._addr_ref[0] = 2
        original = self.state['original']
        try:
            self.sdk.config.set_ad_mask_value(original)
        except BaseException as exc:
            # An acknowledgement can be lost after the hardware accepted it.
            self.state['restore_write_error'] = repr(exc)
        try:
            actual = self.sdk.config.get_ad_mask_value()
            self.state['current'] = actual
            self.state['restoration_verified'] = actual == original
            self.state['restore_pending'] = actual != original
        except BaseException as exc:
            self.state.update(restoration_verified=False, restore_pending=True,
                              restore_read_error=repr(exc))
        try:
            self.journal('ad_mask_restored', self.snapshot())
        except BaseException as exc:
            # A storage failure must never prevent hardware restoration.
            self.state['restore_journal_error'] = repr(exc)
        if not self.state['restoration_verified']:
            raise RuntimeError('Original AD mask restoration not verified: %r' % self.state)
        return self.snapshot()
