"""Bounded passive records of the actual original registration inputs.

Record only after the source call. Preserve its argument/result identities and
exception; diagnostic failures cannot become registration or motion authority.
"""
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from functools import wraps
import inspect
from pathlib import Path
import threading
import time

from .evidence import reference, write_new
from .observation_search_capture import encode


def values(value):
    """Retain exact arrays while exposing immutable measured dataclass fields."""
    if is_dataclass(value):
        return {field.name: values(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, Mapping):
        return {key: values(item) for key, item in value.items()}
    if isinstance(value, tuple):
        return tuple(values(item) for item in value)
    if isinstance(value, list):
        return [values(item) for item in value]
    return value


class RegistrationCapture:
    maximum_records = 32

    def __init__(self, remote, output):
        self.remote = remote
        self.output = Path(output)
        self.output.mkdir()
        self.original = remote._compute_near_field_registration
        self.had_instance_attribute = '_compute_near_field_registration' in remote.__dict__
        self.instance_attribute = remote.__dict__.get('_compute_near_field_registration')
        self.signature = inspect.signature(self.original)
        self.source = reference(inspect.getsourcefile(inspect.unwrap(self.original)))
        self.lock = threading.RLock()
        self.count = 0
        self.rows = []
        self.closed = False
        self.wrapper = self._wrap()
        remote._compute_near_field_registration = self.wrapper

    def _wrap(self):
        @wraps(self.original)
        def invoke(*args, **kwargs):
            result = None
            error = None
            try:
                result = self.original(*args, **kwargs)
                return result
            except BaseException as exc:
                error = dict(type=type(exc).__name__, message=str(exc))
                raise
            finally:
                started = time.perf_counter()
                with self.lock:
                    self.count += 1
                    if not self.closed and self.count <= self.maximum_records:
                        row = dict(sequence=self.count)
                        try:
                            arguments = self.signature.bind(*args, **kwargs).arguments
                            root = self.output/('call_%03d' % self.count)
                            root.mkdir()
                            # All fields originate from the original measured
                            # surface/observation/configuration, never the world.
                            row['record'] = write_new(root/'record.json', dict(
                                kind='original_registration_inputs_v1',
                                source_function=self.source,
                                arguments=encode(values(dict(arguments)), root),
                                result=encode(values(result[:2] if result is not None else None), root),
                                exception=error, inputs_modified=False,
                                verdict_modified=False, execution_authority=False,
                                world_truth_received=False, real_mj_step_calls=0,
                                capture_timing='after original registration returns or raises'))
                        except Exception as exc:
                            row['capture_error'] = type(exc).__name__+': '+str(exc)
                        row['instrumentation_wall_sec'] = time.perf_counter()-started
                        self.rows.append(row)
        return invoke

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            if self.remote._compute_near_field_registration is self.wrapper:
                if self.had_instance_attribute:
                    self.remote._compute_near_field_registration = self.instance_attribute
                else:
                    del self.remote._compute_near_field_registration
            write_new(self.output/'results.json', dict(calls=self.count,
                maximum_records=self.maximum_records, rows=self.rows,
                recording_complete=self.count <= self.maximum_records
                    and all('record' in row for row in self.rows),
                original_results_preserved=True, execution_authority=False))
