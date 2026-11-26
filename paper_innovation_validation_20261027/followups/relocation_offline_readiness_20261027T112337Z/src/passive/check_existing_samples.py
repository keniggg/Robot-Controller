"""Finite saved-data acceptance only; no physical accuracy or filter replay."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import resource
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.dont_write_bytecode = True
CONTEXT = json.loads((HERE/'context.json').read_text())
RUN = Path(CONTEXT['run_dir'])


def identity(p):
    s = p.stat()
    return [s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns]


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    parser = argparse.ArgumentParser(); parser.add_argument('--name', default='existing_r1')
    args = parser.parse_args()
    if not os.path.ismount('/media/zhuyupei/SanStand'): raise SystemExit('SanStand unavailable; no fallback')
    output = RUN/'results'/args.name; output.mkdir()
    from offline_guard import install
    blocked = install(RUN)
    import numpy as np
    from frames import PLANES, ContractError, digest, from_saved
    from recorder import RecordingSession, verify_session
    start, cpu = time.monotonic(), time.process_time()
    archive_manifest = json.loads((RUN/'sources/audit/source_manifest.json').read_text())
    indexed = {r['path']: r for r in archive_manifest['rows']}
    scene = Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions/scene_20261024T013402Z_c524f8be')
    bursts = [p for p in sorted(scene.iterdir()) if p.is_dir() and (p/'summary.json').is_file()]
    plan = []
    for burst in bursts:
        folders = sorted(p for p in (burst/'frames').iterdir() if p.is_dir())
        plan.append({'burst': str(burst), 'frames': [str(folders[i]) for i in (0, len(folders)//2, len(folders)-1)]})
    (output/'input_plan.json').write_text(json.dumps({'selection':'predeclared first/middle/last by original index; no quality selection',
        'scope':'finite sparse historical inputs; not complete filter history', 'sessions':plan},ensure_ascii=False,indent=2)+'\n')
    sources, results, failures = {}, [], []
    for i, row in enumerate(plan):
        session = RecordingSession(output/('historical_%02d'%i), 'legacy_saved')
        try:
            for name in row['frames']:
                folder = Path(name)
                manifest_path = folder/'manifest.json'
                original = manifest_path.read_bytes()
                if digest(original) != indexed[str(manifest_path)]['sha256']:
                    raise ContractError('historical manifest does not match frozen audit source')
                manifest = json.loads(original)
                for f in list(manifest['files']) + ['manifest.json']:
                    p = folder/f; sources[str(p)] = identity(p)
                envelope = from_saved(folder)
                if envelope['source_kind'] != 'legacy_saved': raise ContractError('historical source unexpectedly simulated')
                if not session.submit(envelope): raise ContractError('saved input unexpectedly rejected')
                session.q.join()  # Offline bounded check; not a live throughput claim.
                frame = session.written[-1]
                saved = session.root/frame['folder']
                record = json.loads((saved/'record.json').read_text())
                for plane in PLANES:
                    array = np.load(str(saved/(plane+'.npy')),allow_pickle=False)
                    if array.dtype != envelope['arrays'][plane].dtype or array.tobytes() != envelope['arrays'][plane].tobytes():
                        raise ContractError('plane pixels/dtype changed: '+plane)
                    if array.ndim == 2 and record['planes'][plane]['zero_count'] != int((array == 0).sum()):
                        raise ContractError('zero value preservation mismatch: '+plane)
                mode = record['actual_profile']['value'].get('mode_depth_preset', {})
                results.append(dict(original_frame=str(folder), capture_id=record['capture_id'],
                    original_manifest_sha256=digest(original), six_planes_byte_identical=True,
                    zero_values_preserved=True, original_mode=mode.get('mode'), original_preset=mode.get('preset'),
                    owner_status=record['filter_state']['owner_id']['status'],
                    advanced_status=record['advanced_parameters']['status'],
                    exact_filter_replay_claimed=record['exact_filter_replay_claimed'],
                    physical_accuracy_verified=False))
            summary = session.close()
            check = verify_session(session.root)
            if not summary['all_observed_inputs_accounted'] or not check['passed']:
                raise ContractError('closed historical observation failed accounting/seal')
        except Exception as exc:
            failures.append({'burst': row['burst'],'error':type(exc).__name__+': '+str(exc)})
            if session.accepting:
                session.close()
    changed = [p for p, old in sources.items() if identity(Path(p)) != old]
    old = Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_diagnostics_tool/sessions/scene_20261023T024247Z_40205936/A_20261023T025623Z_43db5d52/frames/000000')
    processed_only = dict(path=str(old), tested=False)
    if old.is_dir():
        try:
            from_saved(old)
            processed_only.update(tested=True, rejected_as_expected=False)
            failures.append({'path':str(old),'error':'processed-only input unexpectedly acquired native planes'})
        except ContractError as exc:
            processed_only.update(tested=True, rejected_as_expected='processed-only' in str(exc), reason=str(exc))
            if not processed_only['rejected_as_expected']: failures.append(processed_only)
    record = dict(status='passed' if len(results)==9 and not failures and not changed else 'failed',
        selected_frames=9, checked_frames=len(results), source_identity_changes=changed,
        input_metadata_files_verified_against_frozen_audit=True,
        all_frame_files_verified_using_original_anchored_manifests=True,
        source_file_count=len(sources), files=sources, results=results, failures=failures,
        processed_only=processed_only,
        old_preset_not_renamed=True, exact_temporal_replay_performed=False, physical_accuracy_verified=False,
        actual_capture_performed=False, forbidden_guard_actions=blocked,
        wall_elapsed_sec=time.monotonic()-start, process_cpu_sec=time.process_time()-cpu,
        peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (output/'result.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps({'argv':[sys.executable,'-I','-B',str(Path(__file__).resolve()),'--name',args.name],
            'cwd':os.getcwd(),'result':str(output/'result.json')},ensure_ascii=False)+'\n')
    print(json.dumps({k:record[k] for k in ('status','checked_frames','source_file_count','source_identity_changes','processed_only','wall_elapsed_sec','process_cpu_sec')},ensure_ascii=False))
    return 0 if record['status']=='passed' else 1


if __name__=='__main__':raise SystemExit(main())
