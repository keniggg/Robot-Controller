"""One stationary native input-rejection probe, no planning or motion.

This script sends the exact recovered right-slider value and target geom.
The native source's original 25 mm per-slider guard must reject it before
applying any fixed-installation contract or checking the measured state.
"""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import sys

from simulation_validation.evidence import checked_path, read_json, reference, write_new
from simulation_validation.native_moveit import NativeMoveIt

MODEL = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
BINARY = '40f32511f9998de7258893fb39c50591a6cf976bcf5cd0719170b0dee2f51521'
NATIVE = '901087402fdd3a9e009357942491468a520044a990c4a843d5fd6d9220b6b730'
CONTRACT = 'fdbcce44300b443f5b23293dc5218bf2914850c80388d558842f826b4752c9eb'
SCENE = '71ba37dce03b4dc57d86ef98e5728574159c7225a005e98a7ec3efabecd7636d'
CAP_M = .025
REJECTION = '50mm aperture exceeded'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('restore', 'restore-isolation', 'fixture-contract', 'build', 'parameters'):
        parser.add_argument('--'+name, type=Path, required=True)
    a = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('original isolation required')
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    receipt = dict(
        schema=1, status='NATIVE_STATIC_INPUT_PROBE_BLOCKED', new_native_recheck_pass=False,
        scope='one original native input-guard diagnostic; no actual-state FCL, planning or permission',
        new_physics_steps=0, native_requests=0, new_actual_state_fcl_checks=0,
        execution_authority=False, planning_authority=False, fixture_token_sent=False,
        measured_left_finger_represented_in_native_state=False, measured_right_clamped=False,
        source_model_sha256=MODEL,
    )
    try:
        rref = reference(a.restore)
        ri = reference(a.restore_isolation)
        c = reference(a.fixture_contract)
        b = reference(a.build)
        p = reference(a.parameters)
        receipt['sources'] = dict(restoration=rref, restoration_isolation=ri,
                                  fixture_contract=c, native_build=b, native_parameters=p)
        r, iso, fixture, build = map(read_json, (rref, ri, c, b))
        if (a.restore.parent != a.restore_isolation.parent
                or a.restore.name != 'post_settle_revalidation.json'
                or a.restore_isolation.name != 'isolation_result.json'
                or not iso['passed'] or iso['returncode'] != 0 or iso['source_changed']
                or iso['boundary_attempts'] or iso['import_violations']
                or not iso['sandbox'] or not iso['seccomp']
                or not r['passed'] or r['status'] != 'POST_SETTLE_REVALIDATION_PASS'
                or r['execution_authority'] or r['model_sha256'] != MODEL
                or not r['source_time_preserved'] or not r['full_integration_vector_exact_after_import']):
            raise ValueError('RESTORATION_PROVENANCE_OR_ISOLATION_UNVERIFIED')
        source_snapshot = read_json(r['snapshot'])
        if (source_snapshot['model_sha256'] != MODEL or source_snapshot['source_step'] != r['source_step']
                or source_snapshot['source_simulated_seconds'] != r['source_simulated_seconds']
                or source_snapshot['source_run_id'] != r['source_run_id']
                or source_snapshot['ctrl'][7] != CAP_M):
            raise ValueError('REBOUND_STATE_OR_ORIGINAL_LIMIT_MISMATCH')
        if (c['sha256'] != CONTRACT or fixture['model']['sha256'] != MODEL
                or fixture['scene']['sha256'] != SCENE or fixture['allowed_pair'] != ['base_link','observed_support']):
            raise ValueError('FIXTURE_SOURCE_IDENTITY_MISMATCH')
        checked_path(fixture['model'])
        if datetime.datetime.now(datetime.timezone.utc) >= datetime.datetime.fromisoformat(
                fixture['expires_utc'].replace('Z','+00:00')):
            raise ValueError('ORIGINAL_FIXTURE_CONTRACT_EXPIRED')
        scene = read_json(fixture['scene'])
        if (build['source']['sha256'] != NATIVE or build['binary']['sha256'] != BINARY
                or build['installed_into_production'] or build['hardware_connected']):
            raise ValueError('ORIGINAL_READ_ONLY_NATIVE_BINARY_NOT_BOUND')
        checked_path(build['source'])
        checked_path(build['binary'])
        checked_path(build['fixture_header'])
        g = r['native_projection']
        q = r['recomputed']['robot_qpos']
        if (len(q) != 8 or not all(math.isfinite(x) for x in q)
                or g['arm_joint_positions_rad'] != q[:6]
                or q[6] != g['left_finger_m'] or q[7] != g['right_finger_m']
                or g['state_matches_strict_urdf_mimic'] or g['permission']):
            raise ValueError('MEASURED_NATIVE_STATE_PROJECTION_MISMATCH')
        if not q[7] > CAP_M:
            raise ValueError('TEST_REQUIRES_REAL_CAPTURED_INPUT_ABOVE_ORIGINAL_RIGHT_FINGER_LIMIT')
        old = {o['id']:o for o in scene['objects']}
        if set(old) != {'diagnostic_target','observed_support','carton_work_support'}:
            raise ValueError('FROZEN_WORK_OBJECTS_CHANGED')
        target = g['diagnostic_target']
        if (target['id'] != 'diagnostic_target' or target['type'] != 'box'
                or target['size'] != old['diagnostic_target']['size']
                or len(target['transform']) != 16 or not all(math.isfinite(v) for v in target['transform'])
                or target['transform'] == old['diagnostic_target']['transform']):
            raise ValueError('NO_EXACT_UPDATED_RESTORE_TARGET')
        for actual in r['fixture_geometry']:
            frozen = old[actual['id']]
            if (actual['id'] == 'diagnostic_target' or actual['weld_id'] != 0
                    or actual['size_m'] != frozen['size']
                    or actual['pos_m'] != [frozen['transform'][i] for i in (3,7,11)]):
                raise ValueError('RESTORED_FIXTURE_GEOMETRY_MISMATCH')
        req = dict(operation='check', start=list(q[:6]), right_finger_position_m=q[7],
                   objects=[target if obj['id']=='diagnostic_target' else obj for obj in scene['objects']])
        receipt.update(request=req, original_right_finger_hard_cap_m=CAP_M,
                       measured_right_minus_cap_m=q[7]-CAP_M,
                       measured_left_right_mimic_residual_m=q[6]+q[7],
                       measured_cad_gap_m=g['CAD_aperture_m'],
                       nominal_target_transform=old['diagnostic_target']['transform'],
                       actual_target_transform=target['transform'],
                       note='Original operand is a native position/command bound, distinct from measured CAD gap. No fixture approval token sent. The left slider is logged as source evidence; the original protocol cannot represent both simultaneously.')
        write_new(out/'measured_native_request.json', req)
        backend = NativeMoveIt(a.build,a.parameters,out/'native',20261119)
        try:
            receipt['native_requests'] = 1
            try:
                got = backend.query(req)
                receipt.update(raw_return=got, unexpected_accepted_request=True)
            except RuntimeError as error:
                receipt['native_runtime_error'] = str(error)
        finally:
            backend.close()
        raw_lines = (out/'native/queries.jsonl').read_text().splitlines()
        if len(raw_lines) != 1:
            raise ValueError('EXPECTED_EXACTLY_ONE_ISSUED_STATIC_CHECK')
        row = json.loads(raw_lines[0])
        receipt['native_queries'] = reference(out/'native/queries.jsonl')
        receipt['native_stdout'] = reference(out/'native/native_stdout.log')
        receipt['native_startup_readiness'] = reference(out/'native/startup_readiness.json')
        if row['request'] != req:
            raise ValueError('NATIVE_REQUEST_BYTES_DIFFER')
        raw_error = row.get('result',{}).get('error')
        receipt['raw_native_response'] = row.get('result')
        if raw_error != REJECTION or row['result'].get('start_valid') is not None:
            raise ValueError('NATIVE_RISK_UNEXPECTED_RESPONSE')
        receipt.update(status='NATIVE_ORIGINAL_INPUT_REJECTED_BEFORE_FCL_AS_EXPECTED',
                       raw_native_rejection_verified=True)
    except (RuntimeError, KeyError, OSError, ValueError, TypeError) as exc:
        receipt.update(reason=str(exc), raw_native_rejection_verified=False)
    write_new(out/'native_measured_state_rejection.json', receipt)
    return 0 if receipt['raw_native_rejection_verified'] else 1


if __name__=='__main__':
    sys.exit(main())
