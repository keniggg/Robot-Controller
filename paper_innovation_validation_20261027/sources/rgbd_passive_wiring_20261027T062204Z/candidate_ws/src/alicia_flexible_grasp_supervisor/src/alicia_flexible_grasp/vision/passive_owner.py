"""Borrow the actual camera owner; never start/configure a device or gate."""
import copy
from contextlib import contextmanager
import sys
from .realsense_manager import RealSenseManager


def notice(observer, method, *args, **kwargs):
    if observer is None:
        return None
    try:
        return getattr(observer, method)(*args, **kwargs)
    except BaseException as exc:
        # Passive recorder failures cannot replace a production return/error.
        try: observer.observation_failed(method, type(exc).__name__+': '+str(exc))
        except BaseException: pass
        return None


class ObservedRealSenseManager(RealSenseManager):
    def __init__(self, *args, passive_observer=None, **kwargs):
        self._passive_observer = passive_observer
        self._passive_read_id = None
        super().__init__(*args, **kwargs)

    def stop(self):
        notice(self._passive_observer, 'owner_boundary', self, 'owner_stop_requested')
        return super().stop()

    def set_depth_preset_mode(self, mode):
        if self.mode_depth_preset is not None and mode != self.mode_depth_preset.mode:
            notice(self._passive_observer, 'owner_boundary', self, 'owner_mode_transition_requested')
        return super().set_depth_preset_mode(mode)

    def read(self):
        observer = self._passive_observer
        self._passive_read_id = notice(observer, 'begin_read', self)
        returned = None
        try:
            returned = super().read()
            return returned
        finally:
            # Includes exceptions AFTER diagnostic.result was set complete,
            # and exceptions from original cleanup. Never infer from result.
            notice(observer, 'end_read', self, self._passive_read_id,
                   getattr(self, 'last_read_diagnostics', None), sys.exc_info()[1], returned)

    @contextmanager
    def _read_stage(self, diagnostic, name):
        observer, read_id = self._passive_observer, self._passive_read_id
        notice(observer, 'stage', read_id, name, 'enter')
        notice(observer, 'diagnostic_reference', read_id, diagnostic)
        try:
            with super()._read_stage(diagnostic, name):
                yield
        except BaseException as exc:
            notice(observer, 'stage', read_id, name, 'error', type(exc).__name__+': '+str(exc), id(exc))
            raise
        else:
            notice(observer, 'stage', read_id, name, 'complete')

    def _raw_frame_diagnostics(self, frames):
        result = None
        try:
            result = super()._raw_frame_diagnostics(frames)
            return result
        finally:
            notice(self._passive_observer, 'raw_frames', self, self._passive_read_id, frames, result)

    def _filter_stationary_depth(self, *args, **kwargs):
        notice(self._passive_observer, 'stage', self._passive_read_id, 'stationary_scope', 'enter')
        try:
            result = super()._filter_stationary_depth(*args, **kwargs)
        except BaseException as exc:
            notice(self._passive_observer, 'stage', self._passive_read_id, 'stationary_scope', 'error', type(exc).__name__+': '+str(exc), id(exc))
            raise
        notice(self._passive_observer, 'stage', self._passive_read_id, 'stationary_scope', 'complete')
        return result

    def _filter_regional_stationary_depth(self, *args, **kwargs):
        # Same class/factory and timing as the base's initialization. Existing
        # SDK filters/visual anchors are never replaced to enable observation.
        if self._regional_stationary is None:
            from .regional_stationary_depth import RegionalStationaryDepth
            self._regional_stationary = RegionalStationaryDepth(self._new_regional_temporal_filter)
        self._regional_stationary._passive_observer = self._passive_observer
        self._regional_stationary._passive_read_id = self._passive_read_id
        return super()._filter_regional_stationary_depth(*args, **kwargs)

    def _reset_stationary_history(self, reason='history_reset'):
        before = getattr(self, '_stationary_history_epoch', None)
        try:
            return super()._reset_stationary_history(reason)
        finally:
            notice(self._passive_observer, 'history_reset', self._passive_read_id,
                   before, getattr(self, '_stationary_history_epoch', None), reason)

    def _passive_encoder_evidence(self, active):
        notice(self._passive_observer, 'encoder_evidence', self._passive_read_id, active)


def make_manager(arguments, observer=None):
    if observer is None:
        return RealSenseManager(**arguments)
    return ObservedRealSenseManager(passive_observer=observer, **arguments)
