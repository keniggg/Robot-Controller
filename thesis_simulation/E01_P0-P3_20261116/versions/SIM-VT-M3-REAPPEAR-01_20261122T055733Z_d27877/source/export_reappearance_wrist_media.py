"""Index and export camera RGB from the original sealed rollout."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import subprocess

from verify_online_physics import read, require, rows, save, sha


def archived(root, seal, path):
    key = path.relative_to(root).as_posix()
    record = seal[key]
    require(path.stat().st_size == record['bytes'] and sha(path) == record['sha256'],
            f'Sealed source changed: {key}')
    return dict(path=key, sha256=record['sha256'], bytes=record['bytes'])


def choose(frames, gate, truth_rows):
    by_frame = {r['frame_id']: r for r in frames}

    def labelled(name, row, basis):
        return name, row['frame_id'], basis

    verified = []
    if truth_rows:
        stages = [(n, by_frame[int(t['frame_id'])], t) for n, t in enumerate(truth_rows)]
        # Locate the first complete-out exposure before resumed approach. Match it to
        # the original registered experiments; later approach clipping is separate.
        last_outside_evidence = next((r for r in reversed(gate.get('outside_observations') or [])), None)
        if last_outside_evidence:
            candidates = [(n, r) for n, r, t in stages
                          if t['geometry_state'] == 'FULLY_OUT_OF_FRAME'
                          and r['frame_id'] <= last_outside_evidence['frame_id']]
        else:
            candidates = [(n, r) for n, r, t in stages
                          if t['geometry_state'] == 'FULLY_OUT_OF_FRAME']
        if candidates:
            first_index, first_outside = candidates[0]
            partial = [r for n, r, t in stages if n < first_index
                       and t['geometry_state'] == 'PARTIALLY_OUT_OF_FRAME']
            if partial:
                verified.append(labelled('partly_out', partial[0], 'sealed independent geometric and raster measurement'))
            verified.append(labelled('fully_out', first_outside, 'sealed independent geometric and raster measurement'))
            last_index = first_index
            while last_index + 1 < len(stages) and stages[last_index + 1][2]['geometry_state'] == 'FULLY_OUT_OF_FRAME':
                last_index += 1
            last_outside = stages[last_index][1]
            if last_outside['frame_id'] != first_outside['frame_id']:
                verified.append(labelled('last_full_out', last_outside, 'sealed independent geometric and raster measurement'))
            for n, r, t in stages[last_index + 1:]:
                if t['geometry_state'] in ('FULLY_IN_FRAME', 'PARTIALLY_OUT_OF_FRAME') and float(t['visible_gt_px'] or '0') > 0:
                    verified.append(labelled('first_visible_reentry', r, 'sealed independent geometric and raster measurement'))
                    break
    else:
        observations = gate.get('outside_observations') or []
        if observations:
            verified.append(labelled('planned_outside_window', observations[len(observations)//2],
                                     'online receipt in frozen outside reference interval, geometry not inferred'))
    anchor = gate.get('new_anchor')
    if anchor:
        verified.append(labelled('restart_anchor_used_by_gate', anchor, 'actual accepted YOLO and frozen re-entry gate receipt'))
    follow = gate.get('post_anchor_updates') or []
    if follow:
        verified.append(labelled('first_current_M3_after_gate_anchor', follow[0], 'actual current M3 gate receipt'))
    return verified


def export(root, use_truth):
    trial = root / 'raw/contact_attempt_001'
    vision = trial / 'vision'
    raw_seal_path = root / 'audit/online_trial_prediction_seal.json'
    raw_seal = read(raw_seal_path)
    require(raw_seal['status'] == 'ONLINE_ARTIFACTS_SEALED_BEFORE_SUPERVISION', 'No current terminal seal')
    seal = raw_seal['identity']
    index = archived(root, seal, vision / 'frames.jsonl')
    exposures = [r for r in rows(vision / 'frames.jsonl') if r['formal_run_exposure'] and r['consumer_completed']]
    require(exposures, 'No actual formal camera frames')
    ga = trial / 'reappearance_continuation.json'
    gate_identity = archived(root, seal, ga) if ga.is_file() else None
    gate = read(ga) if gate_identity else {}
    truth_rows = None
    truth_identity = None
    if use_truth:
        science = root / 'results/reappearance/summary.json'
        truth_table = science.parent / 'stages_by_exposure.csv'
        report = read(science)
        with truth_table.open(encoding='utf-8-sig', newline='') as stream:
            truth_rows = list(csv.DictReader(stream))
        table_sha = sha(truth_table)
        require(report['files']['stages_by_exposure.csv'] == table_sha and len(truth_rows) == len(exposures)
                and all(int(t['frame_id']) == r['frame_id'] and t['frame_uid'] == r['frame_uid']
                        for t, r in zip(truth_rows, exposures)), 'Science output not congruent with sealed exposures')
        truth_identity = dict(table_path=truth_table.relative_to(root).as_posix(), table_sha256=table_sha,
                              summary_path=science.relative_to(root).as_posix(), summary_sha256=sha(science))

    selected = choose(exposures, gate, truth_rows)
    by_frame = {r['frame_id']: r for r in exposures}
    fps = read(root / 'configs/observation_vision.json')['camera_fps']
    stills = []
    for label, fid, basis in selected:
        r = by_frame[fid]
        source = vision / r['rgb_path']
        evidence = archived(root, seal, source)
        require(evidence['sha256'] == r['rgb_sha256'], 'Still index mismatch')
        dest = root / 'screenshots' / f'{label}_{fid:06d}.png'
        with dest.open('xb') as out, source.open('rb') as inp:
            shutil.copyfileobj(inp, out)
        require(sha(dest) == evidence['sha256'], 'Still copy differs')
        stills.append(dict(role=label, observation_basis=basis, frame_id=fid, uid=r['frame_uid'],
                           source_step=r['source_step'], simulation_time_s=r['source_time_s'],
                           source=evidence, dest=dest.relative_to(root).as_posix(), sha256=evidence['sha256']))

    movie = None
    if selected:
        ids = [fid for _, fid, _ in selected]
        start, stop = max(exposures[0]['frame_id'], min(ids)-8), min(exposures[-1]['frame_id'], max(ids)+8)
        require(all(fid in by_frame for fid in range(start, stop+1)), 'No continuous source movie')
        source_frames = []
        for fid in range(start, stop+1):
            r = by_frame[fid]
            expected = vision / 'raw_rgb' / f'{fid:06d}.png'
            require(vision / r['rgb_path'] == expected, 'Sealed frame does not use expected contiguous naming')
            item = archived(root, seal, expected)
            require(item['sha256'] == r['rgb_sha256'], 'Movie index mismatch')
            source_frames.append(dict(frame_id=fid, frame_uid=r['frame_uid'], source_step=r['source_step'],
                                      simulation_time_s=r['source_time_s'], **item))
        dest = root / 'videos' / 'actual_wrist_out_and_return_nominal_15hz.mp4'
        command = ['ffmpeg','-nostdin','-loglevel','error','-n','-framerate',str(fps),'-start_number',str(start),
                   '-i',str(vision/'raw_rgb/%06d.png'),'-frames:v',str(len(source_frames)),
                   '-vf','pad=ceil(iw/2)*2:ceil(ih/2)*2','-c:v','libx264','-threads','2','-pix_fmt','yuv420p',
                   '-metadata','comment=simulation-derived; online-in-loop MuJoCo; same carton instance; new independent initialization; actual wrist exposures',
                   str(dest)]
        result = subprocess.run(command, cwd=root, capture_output=True)
        if result.returncode:
            (root/'logs/reappearance_video_export_stderr.log').write_bytes(result.stderr)
        result.check_returncode()
        probe = subprocess.run(['ffprobe','-v','error','-count_frames','-select_streams','v:0',
                                '-show_entries','stream=nb_read_frames,avg_frame_rate',
                                '-of','json',str(dest)], cwd=root, capture_output=True, check=True)
        probe = json.loads(probe.stdout)['streams'][0]
        n = int(probe['nb_read_frames'])
        num, denom = map(int, probe['avg_frame_rate'].split('/'))
        require(n == len(source_frames) and num == fps*denom, 'Encoded output frame count or rate mismatch')
        movie = dict(path=dest.relative_to(root).as_posix(), bytes=dest.stat().st_size, sha256=sha(dest),
                     decoded_frames=n, playback_nominal_hz=fps, frames=source_frames,
                     scope='Ordinary RGB movie playback at nominal camera cadence; original simulation timestamps are listed per frame.')
    data = dict(status='PASS' if movie else 'STILLS_ONLY_OR_NO_APPROPRIATE_WINDOW',
                original_wrist_rgb_index=index, raw_trial_seal_sha256=sha(raw_seal_path),
                reentry_gate=gate_identity, independent_scope=truth_identity, screenshots=stills,
                movie=movie, new_mj_steps=0, new_render_calls=0, new_inference_calls=0)
    save(root/'results/reappearance_wrist_media_manifest.json', data)
    print(json.dumps(dict(status=data['status'], stills=len(stills), movie_frames=movie and movie['decoded_frames']), ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--use-truth', action='store_true')
    args = parser.parse_args()
    export(args.root.resolve(strict=True), args.use_truth)
