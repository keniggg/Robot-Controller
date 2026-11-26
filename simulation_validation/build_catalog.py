"""Build a finite, hash-bound inventory without importing ROS or contacting services.

Bag digests come from the original sealed manifest and are VERIFIED by the
isolated worker before replay. A catalog alone is not replay acceptance.
"""
import argparse
import json
from pathlib import Path

from .evidence import reference, read_json, write_new
from .catalog import verify_record, load_geometry


def build(record_root):
    ids = json.loads(Path(__file__).with_name('record_ids.json').read_text())
    cases = []
    for index, record_id in enumerate(ids, 1):
        root = Path(record_root) / record_id
        manifest_ref = reference(root / 'manifest.json')
        manifest = read_json(manifest_ref)
        artifacts = {name: reference(root / (name + '.json')) for name in
                     ('authorization', 'recorder_outcome', 'command_result')}
        auth = read_json(artifacts['authorization'])
        cutoff_ns = read_json(artifacts['recorder_outcome'])['minimum_stamp_ns']
        acceptance_ref = auth['startup_acceptance']
        acceptance = read_json(acceptance_ref)
        contract_ref = acceptance['contract']
        contract = read_json(contract_ref)
        params_ref = contract['configuration']
        read_json(params_ref)
        audits = []
        for item in manifest['files']:
            if item['path'].startswith('keyframes_audits/') and item['path'].endswith('.json'):
                ref = dict(path=str(root / item['path']), sha256=item['sha256'],
                           size_bytes=item['size_bytes'])
                data = read_json(ref)
                if (data.get('replay_geometry', {}).get('available') is True
                        and data['snapshot_stamp_ns'] >= cutoff_ns):
                    audits.append((data['snapshot_stamp_ns'], ref, data))
        if not audits:
            raise ValueError('record lacks frozen geometry: ' + record_id)
        _, geometry_ref, audit = min(audits, key=lambda row: (row[0], row[1]['sha256']))
        bag = next(item for item in manifest['files'] if item['path'] == 'keyframes.bag')
        case = dict(id='case_%02d' % index, record_id=record_id, manifest_ref=manifest_ref,
            artifact_refs=artifacts, acceptance_ref=acceptance_ref, contract_ref=contract_ref,
            params_ref=params_ref, historical_source_manifest_ref=acceptance.get('source_manifest'),
            bag_ref=dict(path=str(root / bag['path']), sha256=bag['sha256'], size_bytes=bag['size_bytes']),
            replay_geometry_ref=geometry_ref,
            current_audit_refs=[row[1] for row in sorted(audits,key=lambda row:(row[0],row[1]['sha256']))],
            geometry_timestamps=dict(source_stamp_ns=audit['snapshot_stamp_ns'], bag_receive_ns=None,
                missing_reason='resolved from bag by isolated runner; never replaced with wall time'),
            selection=audit.get('grasp_mode_selection'),
            selection_source_ref=geometry_ref,
            historical_result=manifest['result'], historical_failure_reason=manifest['failure_reason'],
            record_minimum_stamp_ns=cutoff_ns,
            prior_latched_geometry_excluded=True,
            coverage=dict(recorded_input_replay=True, full_task_execution=False,
                mujoco_mj_step=False, complete_robot_model=False,
                geometry_scope='recorded points/OBB/support plane; optional fused surface and inferred box not restored',
                task_scope='original mode-aware task constructor/reset/callback admission and time gates; no execution RPC',
                configuration_scope='sealed startup snapshot; later unrecorded parameter changes are not inferred'))
        verify_record(case)
        load_geometry(case)
        cases.append(case)
    return dict(schema=1, kind='historical_failure_replay_catalog', cases=cases,
                record_root=str(Path(record_root).resolve()), bag_bytes_verified=False,
                historical_failures_do_not_change_with_current_replay=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record-root', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    value = build(args.record_root)
    if args.output:
        from .isolation import _storage
        storage, binding = _storage(args.output, 'ssd')
        result = write_new(args.output, value)
        storage.validate(args.output, expected=binding)
        print(json.dumps(dict(catalog=result, cases=len(value['cases'])), ensure_ascii=False))
    else:
        print(json.dumps(dict(read_only=True, cases=[dict(id=c['id'], record_id=c['record_id'],
            historical_failure_reason=c['historical_failure_reason']) for c in value['cases']]),
            ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
