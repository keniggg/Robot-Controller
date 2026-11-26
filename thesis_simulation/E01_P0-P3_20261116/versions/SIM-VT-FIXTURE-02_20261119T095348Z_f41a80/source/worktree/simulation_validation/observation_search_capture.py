"""Bounded, lossless inputs for replaying original FK proposal calculations.

Capture follows the original calculation. It changes neither its arguments,
clock, return value nor exception. The original five-second report excludes
this measured diagnostic cost; the enclosing task deadline still includes it.
These records carry no path or execution authority.
"""
from dataclasses import asdict
from functools import wraps
import hashlib
import inspect
import io
import json
import math
import os
from pathlib import Path
import threading
import time
from types import MappingProxyType

from .evidence import checked_path, reference, write_new


def encode(value, root):
    import numpy as np
    if isinstance(value, np.ndarray):
        if value.dtype.hasobject:
            raise ValueError('object arrays cannot be diagnostic inputs')
        buffer = io.BytesIO()
        np.save(buffer, value, allow_pickle=False)
        raw = buffer.getvalue()
        path = Path(root)/('array_'+hashlib.sha256(raw).hexdigest()+'.npy')
        if not path.exists():
            with path.open('xb') as stream:
                stream.write(raw)
        ref = reference(path)
        if ref['sha256'] != hashlib.sha256(raw).hexdigest():
            raise ValueError('diagnostic array readback differs')
        return dict(kind='array', file=ref, dtype=value.dtype.str,
                    shape=list(value.shape), writeable=bool(value.flags.writeable))
    if isinstance(value, np.generic):
        return dict(kind='numpy_scalar', dtype=value.dtype.str, value=encode(value.item(), root))
    if isinstance(value, (dict, MappingProxyType)):
        if any(type(k) is not str for k in value):
            raise ValueError('diagnostic mapping requires string keys')
        return dict(kind='mappingproxy' if isinstance(value, MappingProxyType) else 'mapping',
                    items={k: encode(v, root) for k, v in value.items()})
    if isinstance(value, (tuple, list)):
        return dict(kind='tuple' if isinstance(value, tuple) else 'list',
                    items=[encode(v, root) for v in value])
    if type(value) is float and not math.isfinite(value):
        return dict(kind='nonfinite', value=value.hex())
    if value is None or type(value) in (bool, int, float, str):
        return dict(kind='scalar', value=value)
    raise TypeError('unsupported diagnostic value '+type(value).__name__)


def decode(value):
    import numpy as np
    kind = value['kind']
    if kind == 'array':
        result = np.load(checked_path(value['file']), allow_pickle=False)
        if result.dtype.str != value['dtype'] or list(result.shape) != value['shape']:
            raise ValueError('diagnostic array schema differs')
        if type(value['writeable']) is not bool:
            raise ValueError('array mutability must be explicit')
        result.setflags(write=value['writeable'])
        return result
    if kind in ('mapping', 'mappingproxy'):
        items = {k: decode(v) for k, v in value['items'].items()}
        return MappingProxyType(items) if kind == 'mappingproxy' else items
    if kind in ('tuple', 'list'):
        items = [decode(v) for v in value['items']]
        return tuple(items) if kind == 'tuple' else items
    if kind == 'numpy_scalar':
        return np.asarray(decode(value['value']), dtype=value['dtype'])[()]
    if kind == 'nonfinite':
        return float.fromhex(value['value'])
    if kind == 'scalar':
        return value['value']
    raise ValueError('unknown diagnostic encoding')


def write_capture(root, arguments, result, exception, *, robot_description, function):
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    if 'clock' in arguments:
        raise ValueError('capture requires the original default monotonic clock')
    fk, gripper = arguments['fk'], arguments['gripper']
    if type(fk) is not SerialUrdfFk or type(gripper) is not GripperGeometry:
        raise ValueError('exact original FK/CAD types required')
    model = Path(root)/'robot_description.urdf'
    with model.open('x') as stream:
        stream.write(robot_description)
    if reference(model)['sha256'] != fk.model_sha256:
        raise ValueError('FK differs from the recorded parameter model')
    record = dict(schema=1, kind='original_observation_search_inputs_v1',
        source_function=reference(inspect.getsourcefile(function)),
        robot_description=reference(model),
        fk=dict(names=list(fk.names), base=fk.base_frame, tool=fk.tool_frame,
                chain=encode(fk.chain, root), limits=encode(fk.limits, root)),
        gripper=encode(asdict(gripper), root),
        arguments=encode({k: v for k, v in arguments.items() if k not in ('fk', 'gripper')}, root),
        result=encode(result, root), exception=exception,
        capture_timing='after original search; diagnostic cost remains inside enclosing task deadline',
        inputs_modified=False, verdict_modified=False, execution_authority=False,
        real_mj_step_calls=0, hardware_connected=False)
    manifest = os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if manifest:
        record['source_manifest'] = reference(manifest)
    return write_new(Path(root)/'record.json', record)


def restore_arguments(path):
    import numpy as np
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    record = json.loads(Path(path).read_bytes())
    if (record.get('kind') != 'original_observation_search_inputs_v1'
            or record.get('execution_authority') is not False
            or record.get('inputs_modified') is not False):
        raise ValueError('non-authorizing original input record required')
    checked_path(record['source_function'])
    if 'source_manifest' in record:
        checked_path(record['source_manifest'])
    cfg = record['fk']
    fk = SerialUrdfFk(checked_path(record['robot_description']).read_text(),
                     cfg['names'], base=cfg['base'], tool=cfg['tool'])
    expected = decode(cfg['chain'])
    if (len(fk.chain) != len(expected) or not np.array_equal(fk.limits, decode(cfg['limits']))
            or any(a[1] != b[1] or not np.array_equal(a[0], b[0])
                   or not np.array_equal(a[2], b[2]) for a, b in zip(fk.chain, expected))):
        raise ValueError('reconstructed FK differs from captured chain')
    arguments = decode(record['arguments'])
    arguments.update(fk=fk, gripper=GripperGeometry(**decode(record['gripper'])))
    return arguments, record


class ObservationSearchCapture:
    def __init__(self, output, robot_description, *, module=None):
        if module is None:
            from alicia_grasp_modes import reachable_observation_views as module
        self.output = Path(output)
        self.output.mkdir()
        self.model = robot_description
        self.module = module
        self.original = module.generate_reachable_observation_views
        self.count = 0
        self.rows = []
        self.lock = threading.RLock()
        self.closed = False
        self.wrapper = self._wrap(self.original)
        module.generate_reachable_observation_views = self.wrapper

    def _wrap(self, original):
        @wraps(original)
        def invoke(**arguments):
            result = None
            error = None
            try:
                result = original(**arguments)
                return result
            except BaseException as exc:
                error = dict(type=type(exc).__name__, message=str(exc))
                raise
            finally:
                started = time.perf_counter()
                with self.lock:
                    self.count += 1
                    if not self.closed and self.count <= 2:
                        row = dict(sequence=self.count)
                        try:
                            root = self.output/('call_%02d' % self.count)
                            root.mkdir()
                            row['record'] = write_capture(root, arguments, result, error,
                                robot_description=self.model, function=inspect.unwrap(original))
                        except Exception as exc:
                            # A diagnostic failure never replaces a source verdict.
                            row['capture_error'] = repr(exc)
                        row['instrumentation_wall_sec'] = time.perf_counter()-started
                        self.rows.append(row)
                        try:
                            write_new(self.output/('capture_%02d.json' % self.count), row)
                        except Exception as exc:
                            row['receipt_error'] = repr(exc)
        return invoke

    def close(self):
        with self.lock:
            self.closed = True
            if self.module.generate_reachable_observation_views is self.wrapper:
                self.module.generate_reachable_observation_views = self.original
            write_new(self.output/'results.json', dict(calls=self.count, captured=self.rows,
                maximum_captures=2, inputs_modified=False, verdicts_modified=False,
                execution_authority=False, hardware_connected=False))
