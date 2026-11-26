"""Lossless integer-pixel deduplication for isolated observation computation.

The original projection and all of its admission checks execute unchanged.
Only an N x 2 int64 unique operation gets an equivalent scalar sort. Other
inputs/options fall back to NumPy. No sensor, model, timestamp or verdict is
cached. Function-local globals avoid changing NumPy or production modules.
"""
from functools import update_wrapper
from types import FunctionType

import numpy as np


def unique_pixels(values, *args, **kwargs):
    if (args or kwargs != {'axis': 0} or type(values) is not np.ndarray
            or values.dtype != np.dtype('int64') or values.ndim != 2
            or values.shape[1] != 2):
        return np.unique(values, *args, **kwargs)
    if len(values) == 0:
        # The installed NumPy version's empty-axis behavior is authoritative,
        # including a ValueError on older versions.
        return np.unique(values, axis=0)
    low = [int(v) for v in values.min(axis=0)]
    high = [int(v) for v in values.max(axis=0)]
    span = high[1] - low[1] + 1
    # All arithmetic bounds use Python integers before any int64 operation.
    limit = int(np.iinfo(np.int64).max)
    if (span > limit or high[0] - low[0] > limit
            or (high[0] - low[0]) * span + span - 1 > limit):
        return np.unique(values, axis=0)
    keys = (values[:, 0] - low[0]) * span + (values[:, 1] - low[1])
    # Bounded pixel domains permit exact linear-time occupancy, avoiding a
    # repeated sort. At most 8 MiB of int64 counters; large/sparse integer
    # domains retain the scalar-sort fallback with identical row ordering.
    maximum=(high[0]-low[0])*span+span-1
    distinct = (np.flatnonzero(np.bincount(keys)) if maximum<2**20
                else np.unique(keys))
    result = np.empty((len(distinct), 2), dtype=np.int64)
    result[:, 0] = distinct // span + low[0]
    result[:, 1] = distinct % span + low[1]
    return result


class _PixelNumpy:
    unique = staticmethod(unique_pixels)

    def __getattr__(self, name):
        return getattr(np, name)


def _clone(function, replacements):
    namespace = dict(function.__globals__)
    namespace.update(replacements)
    result = FunctionType(function.__code__, namespace, function.__name__,
                          function.__defaults__, function.__closure__)
    result.__kwdefaults__ = function.__kwdefaults__
    return update_wrapper(result, function)


def support_projection():
    from alicia_flexible_grasp.robot.observation_view_guard import (
        validate_observation_support_projection)
    return _clone(validate_observation_support_projection, {'np': _PixelNumpy()})


def observation_search():
    from alicia_grasp_modes.reachable_observation_views import (
        generate_reachable_observation_views)
    return _clone(generate_reachable_observation_views,
                  {'validate_observation_support_projection': support_projection()})


def install(output):
    import os
    from pathlib import Path
    from alicia_grasp_modes import reachable_observation_views as module
    from .evidence import reference, write_new
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('explicit isolated computation required')
    original = module.generate_reachable_observation_views
    replacement = observation_search()
    write_new(Path(output), dict(kind='lossless_integer_pixel_dedup_compute',
        adapter=reference(__file__), original=reference(module.__file__),
        same_search_code=replacement.__code__ is original.__code__,
        original_clock=True, original_gates=True, input_or_timestamp_changes=False,
        scope='search support projection only; no numpy module mutation',
        execution_authority=False))
    module.generate_reachable_observation_views = replacement
    def restore():
        if module.generate_reachable_observation_views is replacement:
            module.generate_reachable_observation_views = original
    return restore
