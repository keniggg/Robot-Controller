#!/usr/bin/env python3
"""Profile recorded candidate preparation without ROS or any motion authority.

The frozen audit supplies exact endpoint matrices and the already-computed
support scheduling evidence. This measures repeated scheduling arithmetic;
it does not substitute for replaying raw RGB-D or live parameter transport.
"""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace as NS

import numpy as np

from alicia_grasp_modes.observe_return_visual import diversified_observation_checks
from alicia_grasp_modes.observation_support_schedule import support_schedule_priority
from alicia_grasp_modes.silhouette_observation_order import (
    diagnostic_coverage_indices, endpoint_schedule_metrics, transform_fingerprint,
    rigid_transform)
from alicia_grasp_modes.silhouette_observation_planning import SilhouetteObservationPlanningMixin
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--audit', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--worktree', required=True, type=Path)
    args = parser.parse_args()
    audit = json.loads(args.audit.read_text())
    diagnostics = audit['observation_failure_diagnostics']
    rows = diagnostics['observation_candidates']
    original = NS(pose_matrix=lambda value: value.matrix)
    fixture = json.loads((args.worktree/'src/alicia_grasp_modes/tests/fixtures/supplement_view_seed_20261023.json').read_text())
    model_path = args.worktree/fixture['model_relative_path']
    model = model_path.read_text()
    fk = SerialUrdfFk(model, ['Joint%d' % i for i in range(1, 7)])
    reference = fk(diagnostics['joint_space_fk_search']['audit']['current_joint_positions'])
    source = diagnostics['source']['captured_audit']
    # The audit reference came through a TF quaternion round trip. Exact-byte
    # identity is checked below when available; metrics must match numerically.
    reference_hash_matches = transform_fingerprint(reference) == source['frozen_tool_reference_sha256']
    with np.load(args.worktree/'src/alicia_grasp_modes/tests/fixtures/supplement_view_seed_20261023.npz') as arrays:
        mount = arrays['tool_from_camera'].copy()
    assert transform_fingerprint(mount) == source['tool_camera_sha256']
    assert fk.model_sha256 == diagnostics['joint_space_fk_search']['audit']['model_sha256']
    variants, cached_support, cached_metrics = [], {}, {}
    for row in rows:
        variant = deepcopy(row)
        variant['sequence'] = NS(pregrasp=NS(matrix=np.asarray(row['base_from_tool'])))
        variant['observation_envelope'] = NS(**row['observation_envelope'])
        variants.append(variant)
        evidence = row['observation_view']['check_scheduling_metrics']
        fingerprint = transform_fingerprint(row['base_from_tool'])
        cached_support[fingerprint] = deepcopy(evidence['measured_support_schedule'])
        cached_metrics[id(variant)] = deepcopy(evidence)
    class CachedSupport:
        def evaluate(self, value):
            # Same validation/fingerprint/copy as the already-warm real cache.
            pose = rigid_transform(value)
            return deepcopy(cached_support[transform_fingerprint(pose)])
    support = CachedSupport()
    distance = float(rows[0]['observation_view']['check_scheduling_metrics']['current_camera_target_distance_m'])
    metric_errors = []
    for variant in variants:
        recorded = cached_metrics[id(variant)]
        measured = endpoint_schedule_metrics(reference,
            original.pose_matrix(variant['sequence'].pregrasp),
            variant['observation_envelope'].minimum_support_clearance_m)
        metric_errors.extend(abs(measured[k]-recorded[k]) for k in (
            'tool_so3_delta_rad', 'tool_translation_delta_m'))
    assert max(metric_errors) < 1e-8, max(metric_errors)
    node = SilhouetteObservationPlanningMixin()
    timings = []
    for _ in range(5):
        durations = {}
        start = time.monotonic()
        probe_order = diversified_observation_checks(variants, .26)
        durations['diversification_sec'] = time.monotonic()-start
        priorities = {}
        def priority(variant):
            pose = original.pose_matrix(variant['sequence'].pregrasp)
            metrics = endpoint_schedule_metrics(reference, pose,
                variant['observation_envelope'].minimum_support_clearance_m)
            result = (support_schedule_priority(support.evaluate(pose)),
                node._observation_information_geometry(metrics,
                    node._observation_information_utility(variant), distance)['information_geometry_rank'])
            priorities[id(variant)] = result
            return result
        start = time.monotonic()
        ordered = tuple(sorted(probe_order, key=priority))
        durations['repeated_metrics_support_sec'] = time.monotonic()-start
        start = time.monotonic()
        coverage = diagnostic_coverage_indices(
            [v['camera_target_distance_m'] for v in ordered],
            [(original.pose_matrix(v['sequence'].pregrasp) @ mount)[:3, 0] for v in ordered], .26)
        coverage = (0, *(index for index in coverage if index != 0))
        coverage = sorted(coverage, key=lambda index: (
            priorities[id(ordered[index])][0], node._observation_information_utility(ordered[index]) <= 0.))
        durations['coverage_sec'] = time.monotonic()-start
        start = time.monotonic()
        reused = tuple(sorted(probe_order, key=lambda variant: (
            support_schedule_priority(cached_metrics[id(variant)]['measured_support_schedule']),
            tuple(cached_metrics[id(variant)]['information_geometry_rank']))))
        durations['reused_metrics_sort_sec'] = time.monotonic()-start
        assert [id(v) for v in reused] == [id(v) for v in ordered]
        assert sorted(coverage) == list(range(len(variants)))
        durations['pure_before_queries_sec'] = sum(durations[k] for k in (
            'diversification_sec', 'repeated_metrics_support_sec', 'coverage_sec'))
        timings.append(durations)
    result = dict(audit_path=str(args.audit), audit_sha256=hashlib.sha256(args.audit.read_bytes()).hexdigest(),
        candidate_count=len(variants), recorded_ik_hint=diagnostics['unknown_observation_scheduling']['endpoint_ik_search_hint'],
        measured_stages=timings, exact_endpoint_inputs=True, mount_hash_verified=True,
        reference_hash_matches=reference_hash_matches, reference_metric_max_error=max(metric_errors),
        support_projection='warm cached evidence from original audit; no raw-source replay',
        live_parameter_transport_measured=False, execution_authority=False,
        model_path=str(model_path), model_sha256=fk.model_sha256)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(candidate_count=len(variants), timings=timings), indent=2))


if __name__ == '__main__':
    main()
