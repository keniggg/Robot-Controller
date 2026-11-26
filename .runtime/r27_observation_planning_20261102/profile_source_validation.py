#!/usr/bin/env python3
"""Whitelisted read-only parameter timings; never initialize a ROS node.

Historical source geometry is used only to time the original source validator.
Live ownership/freshness is not fabricated and this grants no motion authority.
"""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace as NS

started = time.monotonic()
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
moveit_import_sec = time.monotonic()-started
import numpy as np
import rospy
from alicia_grasp_modes.silhouette_observation_planning import SilhouetteObservationPlanningMixin


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    meta = json.loads(args.source.read_text())
    source = deepcopy(meta['source'])
    source['audit'] = deepcopy(meta['source_audit'])
    with np.load(args.source.with_suffix('.npz')) as arrays:
        for key in ('points_base', 'corners_base', 'center_base', 'tool_from_camera', 'base_from_tool'):
            source[key] = arrays[key].copy()
        optical = arrays['base_from_optical'].copy()
        source['arrival_projection'] = {key: arrays[key].copy() for key in (
            'prism_base', 'rgb_valid', 'invalid_integral')}
    source['arrival_projection']['audit'] = deepcopy(meta['arrival_audit'])
    binding = source['binding']
    prepared = NS(ticket=NS(**binding), snapshot=NS(stamp_ns=binding['snapshot_stamp_ns'],
        target_identity=NS(track_id=binding['target_track_id'])), pose_estimator=NS(_T_base_optical=optical))
    reads = []
    allowed = {'/robot_description', '/camera', '/grasp_6d/remote/observation_camera_visibility_margin_px',
        '/grasp_6d/remote/camera_visibility_min_depth_m', '/grasp_6d/remote/camera_visibility_max_depth_m'}
    def get_param(name, default=None):
        assert name in allowed, name
        start = time.monotonic()
        value = rospy.get_param(name, default)
        reads.append(dict(name=name, elapsed_sec=time.monotonic()-start,
            response_json_bytes=len(json.dumps(value).encode())))
        return value
    class Probe(SilhouetteObservationPlanningMixin):
        def _require_unknown_observation_prepared(self, prepared):
            # This diagnostic has no live request or authority to validate.
            # Production still keeps its existing current-request guard.
            pass
        def _diagnostic_observation_planning_active(self):
            return False
        def _camera_intrinsics(self):
            cfg = get_param('/camera', {})
            return NS(**{key:cfg[key] for key in ('width','height','fx','fy','cx','cy','depth_scale')})
        def _tool_from_camera_matrix(self):
            return source['tool_from_camera']
    node = Probe()
    node._observe_return_original = NS(rospy=NS(get_param=get_param))
    node._diagnostic_observation_view_source = source
    node._diagnostic_observation_view_prepared = prepared
    trials = []
    for index in range(5):
        first = len(reads)
        start = time.monotonic()
        error = ''
        try:
            result = node._require_diagnostic_observation_view_source(prepared)
            assert result is source
        except Exception as exc:
            error = type(exc).__name__+': '+str(exc)
        trials.append(dict(index=index, elapsed_sec=time.monotonic()-start,
            parameter_reads=reads[first:], error=error))
    discovery = []
    for _ in range(3):
        start = time.monotonic()
        error = ''
        try:
            rospy.wait_for_service('/compute_ik', timeout=.15)
            service = rospy.ServiceProxy('/compute_ik', GetPositionIK)
        except Exception as exc:
            error = type(exc).__name__+': '+str(exc)
        discovery.append(dict(elapsed_sec=time.monotonic()-start, error=error,
            called_service=False))
    result = dict(moveit_first_import_sec=moveit_import_sec,
        source_metadata=str(args.source), source_sha256=hashlib.sha256(args.source.read_bytes()).hexdigest(),
        trials=trials, readonly_service_discovery=discovery, node_initialized=False,
        live_request_or_freshness_guard_exercised=False, live_parameter_transport_measured=True,
        execution_authority=False, parameter_whitelist=sorted(allowed))
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
