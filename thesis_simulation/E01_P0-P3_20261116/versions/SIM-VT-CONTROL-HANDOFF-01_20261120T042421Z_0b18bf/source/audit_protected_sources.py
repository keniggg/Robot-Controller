"""Read back the bounded execution manifest and the protected inputs."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def git(repo, *args):
    return subprocess.check_output(('git', '-C', str(repo), *args),
                                   env={**os.environ, 'GIT_OPTIONAL_LOCKS': '0'})


def verify(root, production):
    hashes = {}

    def current(path):
        if path not in hashes:
            hashes[path] = digest(path)
        return hashes[path]

    checks = []
    problems = []
    for phase in ('preflight', 'hold', 'screenshots'):
        manifest = root / 'audit' / (phase + '_source_manifest.json')
        directory = root / (phase if phase == 'screenshots' else 'raw/' + phase)
        isolation = load(directory / 'isolation_result.json')
        plan = load(directory / 'command.json')
        identity = current(manifest)
        manifest_matched = identity == isolation['source_manifest_sha256'] == plan['manifest_sha256']
        isolation_matched = isolation['passed'] and not isolation['source_changed']
        readonly = not plan['production_writable']
        checks.append(dict(phase=phase, source_manifest=manifest.name,
                           source_manifest_sha256=identity, manifest_identity_matches=manifest_matched,
                           isolation_pre_after_verification_passed=isolation_matched,
                           production_writable=not readonly))
        if not (manifest_matched and isolation_matched and readonly):
            problems.append(dict(phase=phase, reason='guard_or_manifest_receipt'))
        parsed = load(manifest)
        for section in ('canonical_source_sha256', 'new_source_sha256'):
            pins = parsed[section]
            owner_counts = Counter()
            count_failure = 0
            for name, expected in pins.items():
                path = Path(name)
                try:
                    owner = path.relative_to(root.parent).parts[0]
                except ValueError:
                    owner = 'outside_thesis_versions'
                owner_counts[owner] += 1
                found = current(path) if path.is_file() else None
                if found != expected:
                    count_failure += 1
                    problems.append(dict(phase=phase, section=section, path=name,
                                         expected=expected, found=found))
            checks[-1][section] = dict(entries=len(pins), owners=dict(sorted(owner_counts.items())),
                                       mismatch=count_failure)

    locked = load(root / 'audit' / 'locked_inputs.json')
    copies = []
    for relative, spec in locked.items():
        source, copy = Path(spec['path']), root / relative
        expected = spec['sha256']
        names = {'source': source, 'copy': copy}
        values = {label: current(path) if path.is_file() else None for label, path in names.items()}
        match = values['source'] == expected == values['copy']
        copies.append(dict(relative=relative, source=str(source), expected=expected,
                           readback=values, match=match))
        if not match:
            problems.append(dict(reason='locked_input', relative=relative, values=values,
                                 expected=expected))

    worker = 'simulation_validation/a_physics_worker.py'
    historical = root.parent / 'SIM-VT-SETTLE-03_20261119T161332Z_970a5b/source/worktree' / worker
    overlay = root / 'source/worktree' / worker
    body = overlay.read_bytes()
    first = body.index(b'    # The extra entrypoint exists only in this SSD research copy.')
    last = body.index(b'    parser=argparse.ArgumentParser(description=__doc__)', first)
    narrow_overlay = body[:first] + body[last:] == historical.read_bytes()
    if not narrow_overlay:
        problems.append(dict(reason='worker_diff_exceeds_research_dispatch'))
    source_difference = dict(historical_source=str(historical), historical_sha256=current(historical),
                             research_source=str(overlay), research_sha256=current(overlay),
                             added_dispatch_lines=body[first:last].count(b'\n'),
                             removal_of_dispatch_recovers_historical_bytes=narrow_overlay)
    p_scope = (
        worker, 'simulation_validation/a_physics_run.py',
        'simulation_validation/virtual_execution.py', 'simulation_validation/native_moveit.py',
        'simulation_validation/moveit_native_core.cpp', 'simulation_validation/a_dynamic_model.py',
    )
    reuse = root.parent / 'SIM-REUSE-01_20261119T012026Z_3b8ebc'
    baseline_path = reuse / 'audit/copied_source_manifest.json'
    baseline = load(baseline_path)
    baseline_hash = current(baseline_path)
    sealed = {
        filename: value for value, filename in
        (line.split('  ', 1) for line in (reuse / 'SHA256SUMS').read_text().splitlines() if line)
    }
    if baseline_hash != sealed['audit/copied_source_manifest.json']:
        problems.append(dict(reason='production_baseline_diff_from_archive_sha256'))
    baseline_tree = reuse / 'source_snapshot/.worktrees/protocol-v3-upgrade'
    head = git(production, 'rev-parse', 'HEAD').decode().strip()
    production_scope = git(production, 'ls-files', '--', *p_scope).decode().splitlines()
    current_production = []
    for relative in p_scope:
        expected = baseline['canonical_source_sha256'][str(baseline_tree / relative)]
        readback = current(production / relative)
        current_production.append(dict(relative=relative, baseline_sha256=expected,
                                       current_sha256=readback, matches_baseline=expected == readback,
                                       tracked_in_current_git=relative in production_scope))
        if expected != readback:
            problems.append(dict(reason='scoped_production_diff_from_reuse01_baseline', relative=relative))

    return dict(schema=1, result='PASS' if not problems else 'BLOCKED',
                scope='pinned historical sources and evidence before execution versus post-run current bytes',
                receipt_semantics='the isolation wrapper compared canonical hashes before and after each process',
                known_scope_limits=[
                    'Research source overlay intentionally differs from archived worker.',
                    'Production comparison uses hashes from the archived live-worktree copy manifest, not the historical r1583 override nor Git HEAD.',
                    'This is a path-scoped verification, not a claim about every unpinned repository or archive file.',
                ],
                unique_current_hashes=len(hashes), execution_phases=checks,
                locked_input_count=len(copies), locked_inputs=copies,
                worker_source_difference=source_difference,
                production_git_head=head, production_baseline_path=str(baseline_path),
                production_baseline_sha256=baseline_hash,
                production_comparison=current_production, errors=problems)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', type=Path)
    parser.add_argument('production', type=Path)
    parser.add_argument('receipt', type=Path)
    args = parser.parse_args()
    receipt = verify(args.version.resolve(strict=True), args.production.resolve(strict=True))
    with args.receipt.open('x', encoding='utf-8') as stream:
        json.dump(receipt, stream, ensure_ascii=False, sort_keys=True, indent=2)
        stream.write('\n')
    print(receipt['result'], receipt['unique_current_hashes'], len(receipt['errors']))
    return 0 if receipt['result'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
