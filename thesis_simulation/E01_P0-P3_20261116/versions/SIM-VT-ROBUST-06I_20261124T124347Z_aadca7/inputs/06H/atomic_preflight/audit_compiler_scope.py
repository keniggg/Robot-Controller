"""Static accounting. No XML compiler, MJB loader, ctypes, simulator, or subprocess model calls."""
import hashlib
import json
import re
import zipfile
from pathlib import Path
H=Path(__file__).resolve().parents[1]
A=H.parent/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
R=H/'atomic_preflight'
INC=R/'incident_xml_compiler'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def doc(p):return json.loads(p.read_bytes())
def manifest_hash(root,rel):
    lines=(root/'SHA256SUMS').read_text().splitlines()
    expected=[line.split('  ',1)[0] for line in lines if line.split('  ',1)[1].lstrip('./')==rel]
    if len(expected)!=1 or expected[0]!=sha(root/rel):raise ValueError('provenance: '+rel)
    return expected[0]
def main():
    windows=[]
    for build,fn in (('zero_budget_build','zero_static'),('one_shot_build','one_shot_static')):
        path=R/fn/'receipt.json';r=doc(path)
        if r['status']!='PASS' or r['native_entry_count'] or r['native_return_count'] or r['observation']['sim_time']!=0:raise ValueError('primary')
        if sha(R/fn/'before.bin')!=sha(R/fn/'after.bin') or sha(R/fn/'before.bin')!=sha(H/'inputs/initial.bin'):raise ValueError('state')
        windows.append(dict(raw_receipt=path.relative_to(H).as_posix(),raw_sha256=sha(path),elapsed_ms=r['elapsed_ms'],
            process_pid=r['child_pid'],loaded_elf_sha256=r['elf_sha256'],primary_integration_calls=0,
            successful_xml_compilations=1,compiler_validation_step_calls_implied_by_sealed_library=1))
    archive=doc(INC/'archived_members.json')
    import gzip
    for rel,row in archive.items():
        compressed=INC/row['archive_member']
        if sha(compressed)!=row['member_sha256']:raise ValueError('archive drift '+rel)
        original=gzip.decompress(compressed.read_bytes()) if rel.endswith('.so') else compressed.read_bytes()
        if hashlib.sha256(original).hexdigest()!=row['original_sha256']:raise ValueError('original drift '+rel)
    asm=(INC/'TryCompile_objdump.txt').read_text()
    if not re.search(r'2cf55f:.*callq?\s+3fbbd0 <mj_step@plt>',asm):raise ValueError('unverified compiler call')
    if not re.search(r'2cf568:.*<mj_deleteData@plt>',asm):raise ValueError('lifetime')
    candidates=[]
    for pattern in ('*.mjb','*.MJB','*model*.bin','*compiled*.bin','*model*.mjc'):
        candidates.extend(p for p in H.parent.rglob(pattern) if p.is_file())
    archives=list(H.parent.glob('SIM-VT-ROBUST-*/handoff/*.zip')); members=0; probable=[]
    for path in archives:
        with zipfile.ZipFile(path) as z:
            for member in z.infolist():
                members+=1
                s=member.filename.lower();base=Path(s).name
                if s.endswith('.mjb') or s.endswith('.bin') and ('model' in base or 'compiled' in base):
                    probable.append({'zip':str(path),'member':member.filename})
    rel='controller_integration/static_uy14kcao/result.json'
    old=doc(A/rel); provenance=manifest_hash(A,rel)
    mjb=old['compiled_mjb_sha256']
    g=doc(H/'one_shot_build/build_receipt.json')
    lib=next(Path(k) for k in g['runtime_dependencies'] if 'libmujoco' in k)
    if sha(lib)!=g['runtime_dependencies'][str(lib)]:raise ValueError('runtime drift')
    raw=doc(R/'development_vfs_failure/receipt.json')
    if raw['reason']!='MODEL_COMPILE':raise ValueError('development failure provenance')
    for b in ['one_shot_build','zero_budget_build']:
        imports=set(doc(H/b/'build_receipt.json')['elf_mj_imports'])
        if 'mj_loadModel' not in imports or {'mj_loadXML','mj_compile','mj_parseXML'}&imports:raise ValueError('loader reverted')
    outcome=dict(status='BLOCKED',reason_codes=['ZERO_GLOBAL_MJ_STEP_REQUIREMENT_FAILED','FROZEN_MJB_BYTES_MISSING',
                   'CORRECTED_MJB_BUILDS_NOT_NATIVELY_PREFLIGHTED'],supersedes_global_scope_of='atomic_preflight/summary.json',
          native_primary_state_restore_and_85_distances_previous_xml_build='OBSERVED',corrected_release_native_preflight='NOT_RUN',
          true_native_authorized_trial_count=0,primary_state_mj_step_calls=0,primary_sim_time_advance_s=0,
          primary_actuator_target_dispatches=0,hardware_connections=0,rgbd_exposures=0,yolo_forwards=0,
          proven_implicit_compiler_step_calls=2,total_real_mj_step_calls_lower_bound=2,all_process_zero_mj_step=False,
          exact_count_from_global_entry_instrumentation=None,compiler_step_count_basis='two successful 3.2.3 XML loads; one unconditional TryCompile validation call per successful load',
          orphaned_compiler_data_deleted=True,transient_time_scope='two distinct temporary mjData objects, model dt=0.002 s each',
          primary_state_before_after_equal=True,success_workers=windows,failed_xml_load={'pid':raw['child_pid'],'reported_error':raw['reason'],
                'raw_xml_error_buffer_saved':False,'known_library_step_count_from_that_failure':None,
                'conclusion':'Missing asset keys are consistent with failure before validation; no full-process trace for this attempt.'},
          actual_library_path=str(lib),actual_library_sha256=sha(lib),compiler_call_vaddr='0x2cf55f',compiler_delete_vaddr='0x2cf568',
          reference_source='https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_model.cc#L3777-L3792',
          mjb_file_required='inputs/frozen_stop_bench.mjb',mjb_sha256=mjb,archived_mjb_digest_source=str(A/rel),
          archived_mjb_digest_source_sha256=provenance,loose_filename_search_root=str(H.parent),
          probable_loose_files=[p.relative_to(H.parent).as_posix() for p in candidates],zip_search_pattern='SIM-VT-ROBUST-*/handoff/*.zip',
          zip_archives_searched=len(archives),zip_members_searched=members,probable_archive_members=probable,
          new_release_xml_compilation_enabled=False,new_release_model_loads=0,new_release_native_preflight_allowed=False,
          first_step_permitted=False,final_350ms_stage_duration_verified=False)
    (R/'qualification_receipt.json').write_text(json.dumps(outcome,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':main()
