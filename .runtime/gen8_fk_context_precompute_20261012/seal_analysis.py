#!/usr/bin/env python3
"""Seal offline performance evidence without installing or loading robot code."""
from pathlib import Path
import hashlib
import json

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
SESSION = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
OUT = SESSION / 'gen8_analysis/fk_context_precompute'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    report_path = OUT / 'result.json'
    report = json.loads(report_path.read_text())
    known_path = SESSION / 'gen8_analysis/fk_replay_inputs/original_fk_replay.json'
    known = json.loads(known_path.read_text())['candidates']
    diag = SESSION / 'gen8_analysis/known_fk_current_scene_diagnostic/result.json'
    assert report['passed']
    match = []
    for row in report['unchanged_real_two_second_replays']:
        if row['candidates']:
            q = row['candidates'][0]['q']
            indices = [i for i, endpoint in enumerate(known) if q == endpoint['q']]
            assert indices
            match.append(dict(version=row['version'], repeat=row['repeat'],
                              matching_known_endpoint_indices=indices, maximum_joint_difference_rad=0.))
    baseline = json.loads((STAGE/'base_sha256.json').read_text())
    files = []
    for rel in (*baseline, 'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_endpoint_precompute.py'):
        actual = sha(WORK/rel) if (WORK/rel).exists() else None
        assert actual == baseline.get(rel)
        files.append(dict(path=rel, base_sha256=baseline.get(rel), candidate_sha256=sha(STAGE/rel)))
    receipt = dict(schema=1, analysis_passed=True, installed=False,
        deployment_ready=False, independent_boundary_review_pending=True,
        stage=str(STAGE), files=files,
        production_source_unchanged=True,
        evidence={str(p):sha(p) for p in (report_path,known_path,diag)},
        proposal_patch=dict(path=str(STAGE/'proposal.patch'),sha256=sha(STAGE/'proposal.patch')),
        design=dict(path=str(STAGE/'DESIGN.md'),sha256=sha(STAGE/'DESIGN.md')),
        scripts={str(p):sha(p) for p in (STAGE/'verify_and_benchmark.py',Path(__file__).resolve())},
        exact_known_endpoint_matches=match,
        measured_first_endpoint_completion_sec=[r['audit']['directions'][0]['elapsed_sec']
            for r in report['unchanged_real_two_second_replays'] if r['version']=='prepared'],
        full_path_checked=False, hardware_success_claimed=False,
        decision='Evidence supports eliminating immutable proposal-bound work; independent boundary/contract review is required before integration. Keep complete final endpoint and downstream path gates unchanged.')
    path = OUT/'analysis_receipt.json'
    path.write_text(json.dumps(receipt,indent=2,sort_keys=True)+'\n')
    print(json.dumps(dict(path=str(path),sha256=sha(path),analysis_passed=True),indent=2))


if __name__ == '__main__':
    main()
