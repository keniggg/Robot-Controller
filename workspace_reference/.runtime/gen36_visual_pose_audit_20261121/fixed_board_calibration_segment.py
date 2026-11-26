"""Execute a finite prefix of calculated board observations under the existing live verifier."""
import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
STORE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
STUDY = STORE / 'gen36_board_resume_real_a03'
ENTRY = Path('/tmp/gen36_calibration_wide_UtseSJdG/wider_board_step.py')


def load(path):
    return json.loads(path.read_bytes())


def write(path, value):
    with path.open('x') as f:
        json.dump(value, f, indent=2, allow_nan=False)


def require_storage():
    mount = subprocess.check_output(['findmnt', '-no', 'UUID,FSTYPE', '-T', str(STORE)], text=True)
    if mount.split() != ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'ext4']:
        raise RuntimeError('Selected SSD mount changed')
    fs = os.statvfs(STORE)
    if fs.f_bavail * fs.f_frsize < 2 * 1024**3:
        raise RuntimeError('Insufficient space for another bounded observation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frozen_plan', type=Path)
    parser.add_argument('plan_sha256')
    parser.add_argument('previous', type=Path)
    parser.add_argument('first', type=int)
    parser.add_argument('count', type=int, choices=range(1, 13))
    args = parser.parse_args()
    previous = args.previous
    require_storage()
    if previous.parent != STORE or not 28 <= args.first <= 500:
        raise ValueError('Unexpected starting record')
    payload = args.frozen_plan.read_bytes()
    if hashlib.sha256(payload).hexdigest() != args.plan_sha256:
        raise ValueError('Offline plan changed')
    rows = [json.loads(line) for line in payload.splitlines()]
    assert len(rows) == args.count
    archive = STUDY / ('corridor_segment_s%02d' % args.first)
    archive.mkdir()
    (archive / 'planned_steps.jsonl').write_bytes(payload)
    bindings = load(STUDY / 'roundtrip_plan.json')['source_sha256']
    assert str(ENTRY) in bindings
    write(archive / 'binding.json', dict(previous=str(previous), first=args.first, count=args.count,
          plan_sha256=args.plan_sha256, live_sources=bindings,
          policy='One original live verifier per measurement. Stop on first failure; no retries.'))
    for index, row in enumerate(rows, args.first):
        require_storage()
        end = load(previous / 'terminal.json')
        assert end['status'] == 'completed' and end['commands_published'] == 1 and end['archive_writer']['archive_complete']
        assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p, h in bindings.items())
        joint, words = row['axis'], row['words']
        assert joint in range(1, 7) and words in (-22, 22)
        assert row['lower_plane_mm'] >= 40 and row['lower_edge_px'] >= 20 and row['lower_depth_mm'] >= 120
        actual = load(next(previous.glob('*post_hold_geometry.json')))['accepted_positions_rad'][:6]
        # This comparison only establishes continuity with the selected offline experiment.
        # The live verifier always constructs a fresh envelope from the measured joints.
        divergence = max(abs(math.degrees(q) - predicted) for q, predicted in zip(actual, row['start_deg']))
        if divergence > 1.93359375:
            raise RuntimeError('Measured posture has departed from the offline path by more than one planned increment')
        target = STORE / ('gen36_board_a03_s%02d_j%d' % (index, joint))
        if target.exists():
            raise FileExistsError(target)
        prefix = 's%02d' % index
        command = [str(ROOT / 'tools/with_local_realsense_sdk.sh'), sys.executable, '-B', str(ENTRY),
                   '--out', str(target), '--execute', '--joint', str(joint), '--words', str(words), '--previous', str(previous)]
        write(archive / (prefix + '_command.json'), command)
        with (archive / (prefix + '_stdout.log')).open('x') as stdout, (archive / (prefix + '_stderr.log')).open('x') as stderr:
            code = subprocess.run(command, cwd=ROOT, stdout=stdout, stderr=stderr).returncode
        write(archive / (prefix + '_exit.json'), code)
        if code:
            print(prefix, 'stopped', code, flush=True)
            return code
        checked = load(target / 'terminal.json')
        assert checked['status'] == 'completed' and checked['commands_published'] == 1 and checked['archive_writer']['archive_complete']
        last = load(next(target.glob('*post_hold_geometry.json')))['accepted_positions_rad'][:6]
        print(prefix, 'J%d' % joint, words, [round(math.degrees(q), 3) for q in last], flush=True)
        previous = target
    return 0


if __name__ == '__main__':
    sys.exit(main())
