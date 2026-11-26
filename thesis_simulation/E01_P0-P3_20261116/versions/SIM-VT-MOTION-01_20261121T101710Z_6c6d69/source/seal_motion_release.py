"""Write Windows research and small review ZIPs and verify independent extractions."""
import argparse
import csv
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import zipfile

from make_windows_handoff import LIST_NAME, file_digest, list_bytes, make, member, name_key, verify


AUDITOR = 'source/verify_motion_release.py'
SKIP = {'__pycache__','.git','.pytest_cache','.mypy_cache'}
CHAT = (
    'README_Windows手动交接.md','复现说明.md','reports/SIM-VT-MOTION-01_总报告.md','experiment_manifest.json',
    'configs/motion_evaluation_protocol.json','configs/motion_runtime_freeze.json','configs/motion_parent_dependencies.json',
    'configs/q2_region_support.json','configs/motion_figure_protocol.json','logs/motion_rule_correctness.log',
    'results/acceptance.json','results/baseline_reproduction.json','results/motion_baseline_exact.json',
    'results/causal_candidate_prefix_check.json','results/scoring_receipt.json','results/motion_causal_contract_audit.json',
    'results/causal_replay_per_frame.csv','results/contact_13_frames_comparison.csv','results/good964_bad49_transition.csv',
    'results/gate_metrics_by_sequence.csv','results/coobservation_summary.json','results/coobs_archived_decision_intervals.csv',
    'results/focus_window_diagnostics.csv','results/fixed_pool_motion_comparison.csv','results/fixed_pool_focus.csv',
    'results/fixed_pool_motion_summary.json','results/baseline_context_vote_summary.json','results/causal_context_vote_summary.json',
    'results/motion_reference_error.csv','results/independent_causal_motion_error.csv','configs/fixed_pool_motion_protocol.json',
    'audit/motion_parent_sources.json','audit/figure_rebuild.json',
    AUDITOR,'source/motion_context_veto.py','source/replay_motion.py','source/region_support_q2.py',
    'source/prepare_motion_runtime.py','source/test_motion_context_veto.py',
    'source/mask_propagation.py','source_snapshot/propagation_variant/tracking_with_raster_hook.py',
    'source_snapshot/motion_variant/tracker_motion_hook.py','source_snapshot/motion_variant/tracker_motion_hook.patch',
    'source_snapshot/frozen_visual/tracking_algorithms.py','source_snapshot/frozen_visual/quality_gate.py',
    'source_snapshot/frozen_visual/observation_pilot_vision.py','source_snapshot/frozen_visual/tracking_frozen.json',
    'source_snapshot/frozen_visual/quality_protocol.json','configs/causal_mask_prop_freeze.json',
    'figures/figure_manifest.json',
)
BYTE_TARGET=5_000_000


def save(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def paths(root,include_handoff):
    for p in root.rglob('*'):
        ref=p.relative_to(root)
        if (p.is_symlink() or not p.is_file() or set(ref.parts)&SKIP
                or ref.parts[0]=='handoff' and not include_handoff or ref.as_posix()=='SHA256SUMS'
                or ref.parts[:2] in {('logs','tmp'),('logs','cache')} or p.suffix in ('.pyc','.pyo')):
            continue
        name_key(ref.as_posix())
        yield ref.as_posix()


def check_tables(root, mode):
    ran=subprocess.run([sys.executable,'-I','-B',str(root/AUDITOR),'--root',str(root),'--mode',mode],
                       cwd=root,capture_output=True,check=True)
    return json.loads(ran.stdout)


def independent(root,bundle,listing,expected,mode):
    # Use the registered archive member names and unpack to a separate empty directory.
    verification=verify(bundle,listing)
    with tempfile.TemporaryDirectory(dir=root/'logs/tmp', prefix='unpack_') as tmp:
        dest=Path(tmp)
        with listing.open(encoding='utf-8-sig',newline='') as f:
            expected_files={r['path']:(int(r['bytes']),r['sha256']) for r in csv.DictReader(f)}
        with zipfile.ZipFile(bundle) as z:
            assert set(z.namelist())==set(expected_files)|{LIST_NAME}
            for name in z.namelist():
                name_key(name)
                target=dest/PurePosixPath(name)
                target.parent.mkdir(parents=True,exist_ok=True)
                with z.open(name,'r') as fin,target.open('xb') as fout:
                    shutil.copyfileobj(fin,fout,1048576)
        assert (dest/LIST_NAME).read_bytes()==listing.read_bytes()
        for name,identity in expected_files.items():
            assert file_digest(dest/name)==identity,name
        inferred=check_tables(dest,mode)
        assert inferred==expected
    return dict(status='INDEPENDENT_EXTRACTION_AND_READBACK_PASS', file=bundle.name, bytes=verification['bytes'],
        sha256=verification['sha256'],payload_files=len(expected_files),total_members=len(expected_files)+1,
        package_member_manifest_sha256=verification['manifest_sha256'],readonly_recount=expected,
        full_raw_algorithm_replay_requires_pinned_parent_RGBD=True)


def chat_bundle(root,full_list,include_extra_figure=True):
    bundle=root/'handoff'/f'CHAT_REVIEW_{root.name}.zip'
    listing=root/'handoff'/'CHAT_REVIEW_文件清单.csv'
    with full_list.open(encoding='utf-8-sig',newline='') as f:
        identities={r['path']:r['sha256'] for r in csv.DictReader(f)}
    plot=root/'figures/thesis_png'
    number=root/'figures/source_data'
    extras=[*plot.glob('F02_*.png'),*number.glob('F02_*.json')]
    if include_extra_figure:
        extras.extend([*plot.glob('F03_*.png'),*number.glob('F03_*.json')])
    assert len(extras)==(4 if include_extra_figure else 2)
    supplemental=[*sorted((root/'reports').glob('P*.md')),
                  *sorted((root/'results').glob('*independent*receipt.json')),
                  *sorted((root/'results').glob('*fixed*receipt.json'))]
    names=sorted(set(CHAT)|{p.relative_to(root).as_posix() for p in [*extras,*supplemental]})
    with tempfile.TemporaryDirectory(dir=root/'logs/tmp',prefix='chat_stage_') as tmp:
        stage=Path(tmp)
        refs=[]
        for name in names:
            src=root/name
            dest=stage/name
            dest.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(src,dest)
            h=file_digest(dest)[1]
            assert h==identities[name]
            refs.append(dict(local_path=name,full_relative_path=name,full_content_sha256=h,
                             derivation='unchanged member of full research package'))
        with (stage/'来源对应表.csv').open('x',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,refs[0].keys())
            w.writeheader()
            w.writerows(refs)
        recalculated=check_tables(stage,'chat')
        save(stage/'独立统计复算.json',recalculated)
        chat_payload=sorted(p for p in stage.rglob('*') if p.is_file())
        entries=[]
        candidate_zip=stage/'checked_payload.zip'
        with zipfile.ZipFile(candidate_zip,'x') as z:
            for src in chat_payload:
                name=src.relative_to(stage).as_posix()
                n,h=file_digest(src)
                entries.append({'path':name,'bytes':n,'sha256':h})
                z.write(src,arcname=name,compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
            embedded=list_bytes(entries)
            z.writestr(member(LIST_NAME),embedded)
        if candidate_zip.stat().st_size > BYTE_TARGET:
            if include_extra_figure:
                return chat_bundle(root,full_list,False)
            raise ValueError(f'CHAT_REVIEW exceeds frozen cap with one figure: {candidate_zip.stat().st_size}')
        candidate_zip.rename(bundle)
        with listing.open('xb') as stream:
            stream.write(embedded)
        result=independent(root,bundle,listing,recalculated,'chat')
    bundle.with_name(bundle.name+'.sha256').write_text(result['sha256']+'  '+bundle.name+'\n')
    return result


def seal(root):
    out=root/'handoff'
    assert not list(out.iterdir()) and not (root/'SHA256SUMS').exists()
    full_science=check_tables(root,'full')
    save(root/'audit/portable_scientific_readback.json',full_science)
    packaged=make(root,sorted(paths(root,False)),[])
    listing=out/LIST_NAME
    full=independent(root,out/packaged['file'],listing,full_science,'full')
    save(out/'独立解压核验.json',full)
    chat=chat_bundle(root,listing)
    save(out/'CHAT_REVIEW_独立解压核验.json',chat)
    release=dict(full=full,chat=chat,status='PASS',large_parent_rgbd_copied=False)
    save(out/'交接汇总.json',release)
    all_names=sorted(paths(root,True))
    with (root/'SHA256SUMS').open('x',encoding='utf-8',newline='\n') as f:
        for name in all_names:
            f.write(f'{file_digest(root/name)[1]}  {name}\n')
    subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=root,check=True)
    print(json.dumps({**release,'ssd_files_verified':len(all_names)},ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    seal(a.root.resolve(strict=True))
