"""Check a saved, unsubmitted MoveIt spline against a board-plane limit."""
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import (
    ObservationPathError, ObservationSupportBox, SerialUrdfFk,
    _polynomial, _polynomial_bounds, segment_coefficients,
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(plan_path, board_path, minimum_m):
    plan = json.loads(plan_path.read_text())
    board = json.loads(board_path.read_text())
    record, = plan['queries']
    model = board_path.parent/'robot_description.urdf'
    message = plan_path.parent/(record['label']+'.rosmsg')
    assert record['code'] == 1
    assert digest(model) == plan['active_model_sha256']
    assert digest(message) == record['trajectory_sha256']
    fk = SerialUrdfFk(model.read_text(), record['joint_names'])
    transform = np.asarray(board['T_base_board'])
    normal = transform[:3,2] * np.sign(transform[2,2])
    offset = -normal @ transform[:3,3]
    geometry = GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),
                               np.array([.1175,.155,.0774]),minimum_m)
    opening = board['accepted_positions_rad'][6]
    support = ObservationSupportBox(fk, geometry, opening, normal, offset)
    tracking = .12 + math.pi/4096
    points = [SimpleNamespace(**row) for row in record['points']]
    intervals = []
    minimum = float('inf')
    started = time.monotonic()
    report = dict(plan=str(plan_path),board=str(board_path),board_sha256=digest(board_path),
                  model_sha256=digest(model),trajectory_sha256=digest(message),
                  required_clearance_m=minimum_m,tracking_radius_rad=tracking,
                  planned_duration_sec=points[-1].t_ns*1e-9,waypoints=len(points),
                  proof_covers_nominal_spline_and_tracking_box=True,
                  scope='Offline support-plane certificate. Controller bridge, actual tracking, '
                        'whole-arm collision and board visibility are outside this check.',
                  intervals=intervals,status='uncertified')
    for i,(a,b) in enumerate(zip(points,points[1:])):
        seconds = (b.t_ns-a.t_ns)*1e-9
        coeffs = segment_coefficients(a,b,seconds,6)
        stack = [(0.,1.)]
        while stack:
            left,right = stack.pop()
            lower,upper = _polynomial_bounds(coeffs,left,right)
            remaining = 50. - (time.monotonic()-started)
            if remaining <= 0. or len(intervals)>=2048:
                report['reason'] = 'offline proof budget exhausted'
                return report
            try:
                proof = support.check(lower-tracking,upper+tracking,
                    max_checks=8192,max_seconds=min(1.5,remaining))
            except ObservationPathError:
                proof = {'ok':False}
            if proof['ok']:
                value = proof['minimum_support_clearance_lower_bound_m']
                intervals.append(dict(segment=i,start_u=left,end_u=right,
                    lower_bound_m=value,support_boxes=proof['box_checks']))
                minimum = min(minimum,value)
                continue
            # A failure on the expanded time interval by itself may come
            # from over-enclosure of joint coordinates. Test at a single time.
            middle = (left+right)/2
            q = _polynomial(coeffs,middle)
            try:
                point = support.check(q-tracking,q+tracking,max_checks=8192,max_seconds=.6)
            except ObservationPathError:
                point = {'ok':None}
            if point['ok'] is False:
                report.update(status='counterexample',witness=point,
                              t_sec=a.t_ns*1e-9+middle*seconds)
                return report
            if right-left<1/4096:
                report['reason'] = 'subdivision limit reached'
                return report
            stack.extend(((middle,right),(left,middle)))
    report.update(status='certified_plane_only',clearance_lower_bound_m=minimum,
                  covered_segment_count=len(points)-1,elapsed_sec=time.monotonic()-started)
    return report


if __name__=='__main__':
    plan, board, out = (Path(p) for p in sys.argv[1:4])
    result = check(plan,board,float(sys.argv[4])*.001)
    with out.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print({key:val for key,val in result.items() if key!='intervals'})
