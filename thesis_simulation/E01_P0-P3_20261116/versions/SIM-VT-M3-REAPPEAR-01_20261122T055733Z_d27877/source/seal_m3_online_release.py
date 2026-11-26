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


AUDITOR = 'source/verify_m3_online_release.py'
SKIP = {'__pycache__','.git','.pytest_cache','.mypy_cache'}
CHAT = (
    'README_Windows手动交接.md','复现说明.md','reports/SIM-VT-M3-REAPPEAR-01_总报告.md',
    'experiment_manifest.json','results/acceptance.json','configs/independent_source_contract.json',
    'audit/stop_decision.json','audit/storage_mount.json','reports/墙钟时延报告.md',
    'configs/independent_camera_registration.json','results/init/independent_initialization.json',
    'evidence/observed_start.json','audit/m3_independent_same_worker_readback.json',
    'audit/formal_outer_exec_tool_receipt.json','audit/actual_held_reference_readback.json',
    'plans/approach/native_admission.json','plans/approach/closure_admission.json',
    'plans/approach/reappearance_gate.json','plans/approach/preregistered_excursion.json',
    'audit/reappearance_worker.patch','configs/reappearance_design.json',
    'reports/观察轨迹及原生规划报告.md','source/score_reappearance.py','source/plot_reappearance.py',
    'source_snapshot/native/reappear_geometry.py','audit/formal_outer_receipt.json',
    'raw/contact_attempt_001/reappearance_continuation.json','results/s0_s7_stage_matrix.csv','audit/reappearance_gate_readback.json','audit/reappearance_support_contact_readback.json',
    'configs/m3_online_dependencies.json','audit/frozen_parent_ledger.json',
    'audit/m3_frozen_source_receipt.json','audit/m3_adapter_sources.json','audit/m3_online_vision.patch',
    'audit/independent_native_readback.json','audit/m3_independent_motion_authority_ready.json','results/physical_tactile_readback.json','results/wrist_media_manifest.json',
    AUDITOR,'source/analyze_m3_online.py','source/verify_online_physics.py',
    'source_snapshot/frozen_visual/quality_gate.py','source_snapshot/frozen_visual/tracking_algorithms.py',
    'source_snapshot/frozen_visual/quality_protocol.json','source_snapshot/frozen_visual/tracking_frozen.json',
    'source_snapshot/m3_frozen/region_recovery.py','source_snapshot/m3_frozen/region_support_q2.py',
    'source_snapshot/m3_frozen/region_recovery_protocol.json','source_snapshot/m3_frozen/q2_region_support.json',
    'source/worktree/simulation_validation/m3_online_vision.py',
    'source/worktree/simulation_validation/observation_pilot_vision.py',
    'source/worktree/simulation_validation/research_contact_runtime.py',
    'source/worktree/simulation_validation/research_contact_tactile.py',
    'figures/figure_manifest.json','figures/all_figure_manifest.json','audit/m3_online_figure_rebuild.json','audit/camera_figure_rebuild.json',
    'audit/m3_same_worker_preflight_readback.json','audit/m3_motion_authority_ready.json',
    'reports/新初始化协议.md','audit/init/independent_camera_geometry/camera_geometry_receipt.json',
    'audit/init/independent_camera_settled/camera_settled_receipt.json','figures/camera_figure_manifest.json',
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
        frozen_parent_dependencies_required_to_run_simulation=True)


def chat_bundle(root,full_list,include_extra_figure=True):
    bundle=root/'handoff'/f'CHAT_REVIEW_{root.name}.zip'
    listing=root/'handoff'/'CHAT_REVIEW_文件清单.csv'
    with full_list.open(encoding='utf-8-sig',newline='') as f:
        identities={r['path']:r['sha256'] for r in csv.DictReader(f)}
    plot=root/'figures/thesis_png'
    number=root/'figures/numerical_sources'
    extras=[*plot.glob('F00_*.png'),*number.glob('F00_*.json'),
            *plot.glob('F08_*.png'),*number.glob('F08_*.json')]
    if include_extra_figure:
        extras.extend([*plot.glob('F04_*.png'),*number.glob('F04_*.json'),*plot.glob('F06_*.png'),*number.glob('F06_*.json'),*plot.glob('F07_*.png'),*number.glob('F07_*.json')])
    assert len(extras)%2==0
    supplemental=[*sorted((root/'reports').glob('P*.md')),
                  *sorted((root/'results/coobs').glob('*.json')),
                  *sorted((root/'results/coobs').glob('*.csv')),
                  *sorted((root/'results/reappearance').glob('*'))]
    names=sorted({name for name in CHAT if (root/name).is_file()}|{p.relative_to(root).as_posix() for p in [*extras,*supplemental]})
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
    release=dict(full=full,chat=chat,status='PASS',current_formal_raw_rgbd_included=True,large_parent_rgbd_copied=False)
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
