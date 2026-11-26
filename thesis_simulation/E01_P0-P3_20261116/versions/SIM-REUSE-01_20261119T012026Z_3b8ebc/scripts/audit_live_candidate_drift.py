"""Bind post-snapshot local candidate changes and historical source overlays."""
import argparse
import json
from pathlib import Path

from audit_source_identity import ACTIVE, BASELINE, file_receipt, git, read, write_json


def audit(root):
    recent_path = BASELINE / 'source_manifest_r1621.json'
    prior_path = BASELINE / 'source_manifest_r1592.json'
    accepted_path = BASELINE / 'source_manifest_r1562.json'
    prior, recent, accepted = (
        read(path)['canonical_source_sha256'] for path in (prior_path, recent_path, accepted_path)
    )
    diff = []
    for key in sorted(prior.keys() | recent.keys()):
        if prior.get(key) != recent.get(key):
            current = file_receipt(Path(key))
            diff.append({
                'local_path': key,
                'relative': str(Path(key).relative_to(ACTIVE)),
                'source1592_sha256': prior.get(key), 'source1621_sha256': recent.get(key),
                'local_sha256': current['sha256'], 'current_matches_source1621': current['sha256'] == recent.get(key),
            })
    test_path = BASELINE / 'prepare_delivery_checks_r1622/results.json'
    log = BASELINE / 'prepare_delivery_checks_r1622/collect/stdout.log'
    test = read(test_path)
    matches = [line.strip() for line in log.read_text(encoding='utf-8').splitlines()
               if "has no attribute 'path'" in line]
    sources_dir = root / 'accepted_sources'
    overlays = []
    for name in ('a_physics_run.py', 'a_physics_worker.py', 'production_sensor_graph.py', 'planning_diagnostics.py'):
        item = file_receipt(sources_dir / name)
        expected = accepted[str(ACTIVE / 'simulation_validation' / name)]
        if item['sha256'] != expected:
            raise RuntimeError('GitHub copy differing from source1562')
        blob_oid = git(ACTIVE, 'hash-object', '--no-filters', str(sources_dir / name))
        item['path'] = str((sources_dir / name).relative_to(root))
        item['git_blob_oid'] = blob_oid
        item['source1562_sha256'] = expected
        item['github_commit'] = 'e56551aedf0509160abf646f964e7086b525f543'
        item['github_path'] = (
            'provenance/accepted_completion_r1562/source_overrides/simulation_validation/' + name
            if name == 'planning_diagnostics.py' else 'code/protocol-v3-upgrade/simulation_validation/' + name
        )
        overlays.append(item)
    write_json(root / 'audit/post_snapshot_candidate_source1621.json', {
        'post_snapshot_candidate_source': 1621,
        'verified_manifest': file_receipt(recent_path),
        'delta_from_source1592': diff,
        'r1622_checks': {
            'result': file_receipt(test_path), 'stdout': file_receipt(log), 'collection_errors': matches,
            'all_passed': test['all_passed'], 'physical_steps': test['physical_steps'],
            'qualification_for_new_full_phase_inferred': False,
        },
        'accepted_source1562_frozen_overlays': overlays,
        'scope': 'Audit of later local source at capture time; not a claim about any externally running session.',
    })


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', required=True, type=Path)
    audit(p.parse_args().root.resolve(strict=True))
