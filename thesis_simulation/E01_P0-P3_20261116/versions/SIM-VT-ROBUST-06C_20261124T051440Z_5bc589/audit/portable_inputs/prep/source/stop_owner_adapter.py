"""Inert imports for software reference handoff. No ROS or MuJoCo writer.

Sealed rows from a source file or from software-only planar gap and arm curves.
The two producers share one row index. Index starts at 0 and is owner-private.
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib
import json
import math
import io


# Bound position references of the frozen A model's eight position actuators.
CTRL_RANGE = ((-2.16,2.16),(-1.57,1.57),(-.5,2.35619),(-3.14,3.14),
              (-1.57,1.5),(-3.14,3.14),(-.025,0.),(0.,.025))


@dataclass(frozen=True, init=False)
class ReferenceSchedule:
    _rows: tuple
    path_hash: str
    declared_source: str

    def __init__(self, rows, *, _source=None):
        rows = tuple(tuple(float(v) for v in r) for r in rows)
        if not rows or any(len(r)!=8 or any(not math.isfinite(v) or not lo<=v<=hi
                      for v,(lo,hi) in zip(r,CTRL_RANGE)) for r in rows):
            raise ValueError("invalid eight channel reference or position limit")
        identity = hashlib.sha256(json.dumps(rows,separators=(",",":"),allow_nan=False).encode()).hexdigest()
        if _source is not None:
            raise ValueError("use from_frozen_path for a file identity")
        object.__setattr__(self,"_rows", rows)
        object.__setattr__(self,"path_hash",identity)
        object.__setattr__(self,"declared_source","software_reference_rows")

    @classmethod
    def from_frozen_path(cls, path, expected_hash):
        import numpy as np
        data = Path(path).read_bytes()
        actual = hashlib.sha256(data).hexdigest()
        if actual != expected_hash:
            raise ValueError("frozen path SHA-256 mismatch")
        with np.load(io.BytesIO(data), allow_pickle=False) as arc:
            t, ref = arc["t_s"], arc["ref"]
            if not (t.ndim==1 and ref.shape==(len(t),8) and t[0]==0 and
                    np.allclose(np.diff(t),.002,atol=2e-14,rtol=0)):
                raise ValueError("frozen eight channel source and 2 ms grid required")
            obj = cls(ref)
        object.__setattr__(obj,"path_hash",actual)
        object.__setattr__(obj,"declared_source",str(Path(path).resolve()))
        return obj

    def at(self, index):
        if type(index) is not int or index<0 or index>=len(self._rows):
            raise IndexError("reference index outside immutable schedule")
        return self._rows[index]

    def __len__(self):
        return len(self._rows)


def from_original_spline_and_gap(arm_spline, gap_poly, duration, elapsed_grid):
    """Compose sampled source SourceSpline and original gap quintic, for dry-run only.

    The sealed source sampler returns positions and velocities. Its frozen numeric
    kernel evaluates the gap exactly as VirtualExecution.next_command does. No
    original graph, transport or writer is instantiated. Both arrays become one
    immutable row before the software owner can advance.
    """
    from simulation_validation.trajectory_component import SourceSpline
    from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
    if type(arm_spline) is not SourceSpline or not math.isfinite(duration) or duration<=0:
        raise ValueError("sealed source arm spline and bounded gap curve required")
    rows = []
    for t in elapsed_grid:
        if t<0 or t>duration:
            raise ValueError("input grid outside sealed curve")
        q,_ = arm_spline.sample(t)
        gap = float(_polynomial(gap_poly,t/duration)[0])
        rows.append(tuple(q)+(-gap/2.,gap/2.))
    return ReferenceSchedule(rows)
