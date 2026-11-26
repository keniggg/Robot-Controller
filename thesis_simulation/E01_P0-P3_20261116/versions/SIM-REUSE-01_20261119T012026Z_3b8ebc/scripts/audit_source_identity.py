"""Read-only byte comparison of local working sources and two authenticated export manifests."""
import argparse
import collections
import csv
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import time


MAIN = Path('/home/zhuyupei/alicia_wa_full')
ACTIVE = MAIN / '.worktrees/protocol-v3-upgrade'
MAINT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
BASELINE = MAINT / 'simulation_supplement_completion_20261109T041430Z'
NOV12 = MAINT / 'github_source_snapshot_20261112_r2'
NOV14 = MAINT / 'github_source_sync_20261114_r1615'
MANIFEST_FILES = (NOV12 / 'repository/SOURCE_MANIFEST.jsonl', NOV14 / 'SOURCE_MANIFEST.jsonl')
VERIFICATIONS = (NOV12 / 'upload_verification.json', NOV14 / 'upload_verification.json')
PREFIX_MAP = {'code/workspace-main/': MAIN, 'code/protocol-v3-upgrade/': ACTIVE}
UTF8 = 'utf-8'


def command(*args):
    return subprocess.check_output(args, text=True).strip()


def git(path, *args):
    return command('git', '--no-optional-locks', '-C', str(path), *args)


def read(path):
    return json.loads(path.read_text(encoding=UTF8))


def write_json(path, value):
    with path.open('x', encoding=UTF8) as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write('\n')


def sha_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def file_receipt(path):
    return {'path': str(path), 'sha256': sha_file(path), 'bytes': path.stat().st_size}


def local_file(snapshot_path):
    for prefix, root in PREFIX_MAP.items():
        if snapshot_path.startswith(prefix):
            path = Path(snapshot_path[len(prefix):])
            if path.is_absolute() or '..' in path.parts:
                raise ValueError('invalid archive relative path')
            return root / path
    raise ValueError('unsupported archive path prefix: ' + snapshot_path)


def load_manifest(path):
    with path.open(encoding=UTF8) as handle:
        entries = {entry['path']: entry for entry in map(json.loads, handle)}
    return entries


def bind_source(path, cache):
    if path in cache:
        return cache[path]
    try:
        st = path.lstat()
        if stat.S_ISLNK(st.st_mode):
            record = {'mode': '120000', 'sha256': hashlib.sha256(os.fsencode(os.readlink(path))).hexdigest()}
        elif stat.S_ISREG(st.st_mode):
            record = {'mode': '100755' if st.st_mode & stat.S_IXUSR else '100644', 'sha256': sha_file(path)}
        else:
            record = {'mode': 'other', 'sha256': ''}
        end = path.lstat()
        if (st.st_dev, st.st_ino, st.st_size, st.st_ctime_ns, st.st_mtime_ns) != (
                end.st_dev, end.st_ino, end.st_size, end.st_ctime_ns, end.st_mtime_ns):
            record = {'mode': 'unstable', 'sha256': ''}
    except FileNotFoundError:
        record = {'mode': 'missing', 'sha256': ''}
    except OSError:
        record = {'mode': 'unreadable', 'sha256': ''}
    cache[path] = record
    return record


def comparison(local, historical):
    if historical is None:
        return 'absent_from_snapshot'
    if local['mode'] in {'missing', 'unreadable', 'unstable', 'other'}:
        return local['mode']
    if local['mode'] != historical['mode']:
        return 'mode_or_type_changed'
    if local['sha256'] != historical['sha256']:
        return 'content_changed'
    return 'match'


def save_rows(path, rows, fields):
    with path.open('x', encoding=UTF8, newline='') as f:
        stream = csv.DictWriter(f, fieldnames=fields)
        stream.writeheader()
        stream.writerows(rows)


def compare_release(root, remote):
    manifests, receipts = [], []
    for path, previously_verified, ref in zip(MANIFEST_FILES, VERIFICATIONS, remote['commits']):
        commit = ref['sha']
        expected = read(previously_verified)
        contents = file_receipt(path)
        oid = git(MAIN, 'hash-object', '--no-filters', str(path))
        expected_digest = expected.get('source_manifest_sha256', expected.get('manifest_sha256'))
        if commit != expected['commit'] or contents['sha256'] != expected_digest or oid != remote['manifest_blob_oids'][commit]:
            raise RuntimeError('GitHub manifest identity differs')
        manifests.append(load_manifest(path))
        receipts.append({'commit': ref, 'manifest': contents, 'git_blob_oid': oid,
                         'publication_historical_full_readback': file_receipt(previously_verified),
                         'source_file_count': len(manifests[-1])})
    old, fresh = manifests
    picks = {a['path'] for a in remote['selected_remote_file_oids'] if a['path'].startswith('code/')}
    for record in remote['selected_remote_file_oids']:
        path, commit, actual = record['path'], record['ref'], record['blob_sha1']
        if path.startswith('provenance/'):
            continue
        manifest = fresh if commit == remote['commits'][-1]['sha'] else old
        if path not in manifest:
            if record['error'] != 'NOT_FOUND':
                raise RuntimeError('Unexpected absence in archival manifest: ' + path)
            continue
        expected = manifest[path].get('git_oid')
        if expected is None:
            tree_row = git(NOV12 / 'repository', 'ls-tree', commit, '--', path)
            expected = tree_row.split()[2]
        if actual != expected:
            raise RuntimeError('Direct GitHub blob disagrees: ' + path)
    grouped = {'nov12_current': collections.defaultdict(collections.Counter),
               'nov14_current': collections.defaultdict(collections.Counter),
               'nov12_nov14': collections.defaultdict(collections.Counter)}
    dirty, selected = [], []
    cache = {}
    for path in sorted(old.keys() | fresh.keys()):
        relative = Path(path)
        stem = '/'.join(relative.parts[:3])
        tree = '/'.join(relative.parts[:2])
        a, b = old.get(path), fresh.get(path)
        current = bind_source(local_file(path), cache)
        va, vb = comparison(current, a), comparison(current, b)
        transition = ('added' if a is None else 'removed' if b is None else 'same'
                      if (a['sha256'], a['mode']) == (b['sha256'], b['mode']) else 'changed')
        for name, verdict in [('nov12_current', va), ('nov14_current', vb), ('nov12_nov14', transition)]:
            for scope in ['all', tree, stem]:
                grouped[name][scope][verdict] += 1
        row = {'archive_path': path, 'local_path': str(local_file(path)),
               'nov12_sha256': a['sha256'] if a else '', 'nov14_sha256': b['sha256'] if b else '',
               'current_sha256': current['sha256'],
               'nov12_mode': a['mode'] if a else '', 'nov14_mode': b['mode'] if b else '',
               'current_mode': current['mode'], 'nov12_current': va, 'nov14_current': vb,
               'nov12_nov14': transition}
        if path in picks:
            selected.append(row)
        if transition != 'same' or va != 'match' or vb != 'match':
            dirty.append(row)
    fields = tuple(selected[0])
    save_rows(root / 'audit/github_core_source_comparison.csv', selected, fields)
    save_rows(root / 'audit/github_snapshot_worktree_differences.csv', dirty, fields)
    return {'github_manifests': receipts, 'comparisons': grouped, 'priority_source_rows': len(selected),
            'changed_or_added_or_missing_path_rows': len(dirty),
            'scope': 'All paths declared in the two independently read-back GitHub source export manifests. '
                     'Files added locally outside either historical export may be listed by worktree status, '
                     'but are outside archived identity comparisons.'}, cache


def milestones(root, remote, cache):
    m_old, m_new = [BASELINE / f'source_manifest_r{i}.json' for i in (1562, 1592)]
    a, b = [read(p)['canonical_source_sha256'] for p in [m_old, m_new]]
    override = BASELINE / 'support_diagnostic_plan_r1592/before/planning_diagnostics.py'
    diffs = [{'path': p, 'source1562': a.get(p), 'source1592': b.get(p),
              'local': bind_source(Path(p), cache)['sha256']}
             for p in sorted(a.keys() | b.keys()) if a.get(p) != b.get(p)]
    key = str(ACTIVE / 'simulation_validation/planning_diagnostics.py')
    hold = file_receipt(override)
    remote_override = next(v for v in remote['selected_remote_file_oids'] if v['path'].startswith('provenance/'))
    hold['remote_oid'] = remote_override['blob_sha1']
    hold['git_oid'] = git(MAIN, 'hash-object', '--no-filters', str(override))
    if hold['git_oid'] != hold['remote_oid'] or hold['sha256'] != a[key]:
        raise RuntimeError('Accepted diagnostic override differs')
    all_status = {}
    for source, manifest, frozen in [(1562, a, m_old), (1592, b, m_new)]:
        statuses = collections.Counter()
        for name, hash_value in manifest.items():
            current = bind_source(Path(name), cache)
            if current['sha256'] == hash_value:
                statuses['match'] += 1
            elif current['mode'] in {'missing', 'unreadable', 'unstable', 'other'}:
                statuses[current['mode']] += 1
            else:
                statuses['content_changed'] += 1
        all_status[source] = dict(receipt=file_receipt(frozen), canonical_count=len(manifest), current=statuses)

    r1583 = BASELINE / 'link_r1581/experiments/clock_full_r1583'
    r1599 = BASELINE / 'link_r1597/experiments/support_diagnostic_full_r1599'
    runtime = {}
    for trial, review, folder in [(1583, 1589, r1583), (1599, 1600, r1599)]:
        p = BASELINE / f'runtime_review_r{review}/results.json'
        review_json = read(p)
        expected = remote['validation_status']['accepted_milestone' if trial == 1583 else 'latest_full_task']
        details = file_receipt(p)
        if details['sha256'] != expected['review_ref']['sha256']:
            raise RuntimeError('Local sealed review and GitHub disagree')
        result = {name: review_json.get(name) for name in
                  ('original30_checks_passed', 'all32_evidence_checks_passed', 'candidate_full_phase_passed',
                   'classification', 'physical_steps', 'simulation_time_sec', 'physics_wall_sec', 'actions',
                   'closure_completed', 'lift_tested', 'hardware_acceptance', 'real_time_performance_accepted',
                   'phase_counts', 'source_manifest', 'trajectory')}
        result.update(review=details, command=file_receipt(folder / 'command.json'), plan=file_receipt(folder / 'plan.json'),
                      model=file_receipt(folder / 'physics/scene/model.xml'), full_task_root=str(folder))
        trajectory = Path(result['trajectory']['path'])
        result['trajectory_bytes_sha256_verified'] = sha_file(trajectory) == result['trajectory']['sha256']
        runtime[trial] = result
    proc = BASELINE / 'prepare_order_component_r1608/results.json'
    component = read(proc)
    receipt = file_receipt(proc)
    if receipt['sha256'] != remote['validation_status']['latest_component']['result_ref']['sha256']:
        raise RuntimeError('Archived component review hash differs')
    diagnosis_path = ACTIVE / '.runtime/simulation_resume_r1017/staging_resume_r1578/prepare_stationary_r1599/ROOT_CAUSE.md'
    return {
        'source_manifests_and_current_local': all_status,
        'source1562_source1592_diff': diffs,
        'source1562_planning_diagnostics_override': hold,
        'physical_runs': runtime,
        'prepare_component_1608': {k: component[k] for k in ('all_passed', 'executed', 'candidate_repair_applied',
                                                            'physical_steps', 'component_only')},
        'prepare_component_1608_receipt': receipt,
        'prepare_1599_independent_diagnosis': file_receipt(diagnosis_path),
    }


def worktrees(root):
    listing = git(MAIN, 'worktree', 'list', '--porcelain')
    trees = []
    for chunk in listing.split('\n\n'):
        info = dict(entry.split(' ', 1) for entry in chunk.splitlines() if ' ' in entry)
        path = Path(info['worktree'])
        status = git(path, 'status', '--porcelain=v2', '--untracked-files=normal')
        name = ('workspace_main' if path == MAIN else path.name)
        out = root / 'audit' / (name + '_git_status_porcelain.txt')
        with out.open('x', encoding=UTF8) as handle:
            handle.write(status + ('\n' if status else ''))
        trees.append({'path': str(path), 'head': info.get('HEAD'), 'branch': info.get('branch'),
                      'status_row_counts': collections.Counter(a.split()[0] for a in status.splitlines()),
                      'git_status_file': str(out.relative_to(root)), 'git_status_sha256': sha_file(out),
                      'simulation_validation_present': (path / 'simulation_validation/a_physics_run.py').is_file(),
                      'simulation_validation_tracked': bool(git(path, 'ls-files', 'simulation_validation'))})
    return trees


def main(root):
    t0 = time.monotonic()
    local_date = dt.datetime.now(dt.timezone.utc)
    if not (root / 'audit/github_live_readback.json').is_file():
        raise RuntimeError('Live GitHub reference receipt missing')
    remote = read(root / 'audit/github_live_readback.json')
    result = {'scanned_at_utc': local_date.isoformat(), 'worktrees': worktrees(root),
              'known_host_processes_at_initial_observation': [],
              'absence_scope': 'Scoped host PID/cwd observation, does not infer past or remote Windows activity.'}
    results, cache = compare_release(root, remote)
    result.update(results)
    result['milestones'] = milestones(root, remote, cache)
    result['elapsed_wall_s'] = time.monotonic() - t0
    write_json(root / 'audit/source_identity_and_milestones.json', result)
    print(f"byte-compared {len(cache)} local identities in {result['elapsed_wall_s']:.3f} s")


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    main(p.parse_args().root.resolve(strict=True))
