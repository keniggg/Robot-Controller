"""Add binding-only receipts for already closed R1261/R1266 traces.

Never run MuJoCo, edit source or historical results, or reinterpret a truncated
digest as a complete-file digest. All seven old digests must uniquely identify
their closed file or a prefix within its last 64 KiB before any receipt is made.
"""
import hashlib
import json
import math
from pathlib import Path
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.closure_phase import loaded_opposed_contact

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT=C/'finger_trace_sealing_r1268'
TAIL=65536
SEEN={}


def need(ok,why):
    if not ok: raise ValueError(why)


def identity(path):
    st=Path(path).stat()
    return (st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns)


def raw(path,expected=None):
    path=Path(path)
    need(path.is_file() and path.stat().st_size<=32*1024**2,'bounded regular evidence required: '+str(path))
    before=identity(path); data=path.read_bytes(); after=identity(path)
    need(before==after,'evidence changed while read: '+str(path))
    digest=hashlib.sha256(data).hexdigest()
    need(expected is None or expected==digest,'bound evidence SHA256 differs: '+str(path))
    if str(path) in SEEN: need(SEEN[str(path)]==before,'evidence changed between reads: '+str(path))
    SEEN[str(path)]=before
    return data,dict(path=str(path),sha256=digest)


def document(ref):
    path=Path(ref['path']); data,actual=raw(path,ref['sha256'])
    need(actual==ref,'canonical two-field evidence reference required')
    return json.loads(data)


def source_file(path,expected):
    """Hash large frozen vendor artifacts without loading them into memory."""
    path=Path(path);before=identity(path);digest=hashlib.sha256()
    with path.open('rb') as stream:
        while True:
            block=stream.read(1024*1024)
            if not block:break
            digest.update(block)
    need(identity(path)==before,'source changed while hashing: '+str(path))
    need(digest.hexdigest()==expected,'frozen source SHA256 differs: '+str(path))
    if str(path) in SEEN:need(SEEN[str(path)]==before,'source changed between reads: '+str(path))
    SEEN[str(path)]=before


def finite_vector(values,size,label):
    need(type(values) is list and len(values)==size,label+' shape differs')
    need(all(type(v) in (float,int) and math.isfinite(v) for v in values),label+' is nonfinite')


def first_record_matches(original,row,label):
    if original is None: need(row is None,label+' missing historical occurrence'); return
    need(row is not None and type(original) is dict,label+' recorded occurrence differs')
    need(all(k in row and row[k]==v for k,v in original.items()),label+' first original record differs')


def loaded(contact):
    try:
        loaded_opposed_contact(contact); return True,None
    except (KeyError,TypeError,ValueError) as exc:
        return False,str(exc)


def prefix_proof(data,old):
    closed=hashlib.sha256(data).hexdigest(); n=len(data)
    if old==closed:
        return dict(original_digest_matches_closed_prefix=True,original_prefix_bytes=n,
            unflushed_tail_bytes=0,closed_bytes=n,prefix_search_tail_limit_bytes=TAIL,prefix_match_count=1,
            original_digest_matches_complete_closed_file=True)
    offset=max(0,n-TAIL); digest=hashlib.sha256(data[:offset]); matches=[]
    if digest.copy().hexdigest()==old: matches.append(offset)
    for index,value in enumerate(data[offset:],offset+1):
        digest.update(bytes((value,)))
        if digest.copy().hexdigest()==old: matches.append(index)
    need(len(matches)==1,'old digest is not a unique last-64KiB prefix; STOP')
    end=matches[0]; need(offset<=end<n,'old digest does not cover a proper bounded prefix')
    need(hashlib.sha256(data[:end]).hexdigest()==old,'independent prefix digest proof differs')
    return dict(original_digest_matches_closed_prefix=True,original_prefix_bytes=end,
        unflushed_tail_bytes=n-end,closed_bytes=n,prefix_search_tail_limit_bytes=TAIL,prefix_match_count=1,
        original_digest_matches_complete_closed_file=False)


def window(record):
    data,ref=raw(record['path'],record['sha256'])
    need(data.endswith(b'\n'),'recorded window is not closed')
    rows=[json.loads(line) for line in data.splitlines()]
    need(len(rows)==132,'132 original window rows required')
    for index,row in enumerate(rows):
        need(row['real_mj_step_calls']==row['round_step']==107310+index,'window step layout differs')
        state=row['state']; finite_vector(state,140,'original integration state')
        measured=row['measurement']
        finite_vector(measured['joint_qpos'],8,'original measured qpos')
        finite_vector(measured['joint_qvel'],8,'original measured qvel')
        finite_vector(measured['ctrl'],8,'original measured ctrl')
        # Fixed 8191 layout: time1, qpos15, qvel14, act0,
        # warmstart14, ctrl8. Cross-check the independent saved measurement.
        need(state[0]==row['simulation_time_sec'],'window time/state differ')
        need(state[1:9]==measured['joint_qpos'],'window qpos/state layout differs')
        need(state[16:24]==measured['joint_qvel'],'window qvel/state layout differs')
        need(state[44:52]==measured['ctrl'],'window ctrl/state layout differs')
    return rows,ref


def study(name,manifest_name,module,baseline_case,expected_cases):
    directory=C/name
    result_data,result_ref=raw(directory/'results.json'); result=json.loads(result_data)
    iso_data,iso_ref=raw(directory/'isolation_result.json'); iso=json.loads(iso_data)
    command_data,command_ref=raw(directory/'command.json'); command=json.loads(command_data)
    manifest_data,manifest_ref=raw(C/manifest_name); manifest=json.loads(manifest_data)
    criteria_ref=result['criteria']; criteria=document(criteria_ref)
    need(iso['passed'] is True and iso['returncode']==0,'original isolation did not pass')
    need(not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts'],'original isolation violations')
    need(iso['source_manifest_sha256']==manifest_ref['sha256']==command['manifest_sha256'],'original source binding differs')
    need(command['manifest']==manifest_ref['path'],'original command manifest path differs')
    need(command['output']==str(directory) and command['backend']=='ssd','original output/backend differs')
    need(command['hardware_access'] is False and command['production_writable'] is False and command['network_permitted'] is False,
         'original isolation scope differs')
    argv=command['command']; sequence=['-m',module,'--criteria',criteria_ref['path']]
    need(sum(argv[i:i+len(sequence)]==sequence for i in range(len(argv)))==1,'original command module/criteria differs')
    need(result['diagnostic_complete'] and result['baseline_reproduced'],'original study is incomplete')
    need(result['complete_task_trials']==0 and result['full_task_success'] is None and result['lift_tested'] is False,
         'original observational scope differs')
    need([row['name'] for row in result['cases']]==expected_cases,'original frozen cases differ')
    if name=='finger_response_r1261':
        original_plan=criteria
    else:
        need(criteria['source_manifest']==manifest_ref,'control plan actual source differs')
        original_plan=document(criteria['original_diagnostic_plan'])
    need(original_plan['state_spec']==8191 and original_plan['state_size']==140,'original fixture layout differs')
    original_window,window_ref=window(original_plan['recorded_window'])
    threshold=original_plan['original_engineering_stability_criteria']['max_finger_error_m']
    need(threshold==.001,'original 1mm threshold differs')
    audits=[]
    for path in sorted(directory.glob('imports.*.json')):
        data,audit_ref=raw(path); audit=json.loads(data)
        need(audit['complete'] is True and audit['violations']==[],'original import audit incomplete')
        for source in audit['sources']:
            need(source['sha256']==source['expected_sha256'],'original imported source mismatch')
            if source['category']=='project':
                need(manifest['canonical_source_sha256'].get(source['path'])==source['sha256'],'original manifest import mismatch')
            source_file(source['path'],source['sha256'])
        audits.append(audit_ref)
    need(len(audits)==iso['imported_source_audits'] and bool(audits),'original import audit count differs')
    receipt=dict(schema=1,kind='closed_finger_trace_sealing_v1',evidence_binding_only=True,all_cases_passed=True,
        original_results=result_ref,isolation=iso_ref,source_manifest=manifest_ref,criteria=criteria_ref,
        command=command_ref,import_audits=audits,recorded_window=window_ref,
        verifier=reference(__file__),physical_trial_repeated=False,new_mj_step_calls=0,
        original_results_modified=False,original_traces_modified=False,source_trajectory_reread=False,
        original_trace_reference_scope='original digest is proved for the indicated closed-file prefix only; use closed_trace for complete bytes',
        qualification_passed=None,simulation_phase_success=None,full_task_success=None,lift_tested=False,cases=[])
    for original in result['cases']:
        old=original['trace']; path=directory/(original['name']+'.jsonl')
        need(old['path']==str(path),'original trace identity differs')
        data,closed_ref=raw(path)
        proof=prefix_proof(data,old['sha256'])
        need(data.endswith(b'\n'),'closed trace final newline absent')
        rows=[json.loads(line) for line in data.splitlines()]
        need(len(rows)==1000 and original['physical_steps']==1000 and original['diagnostic_complete'],'1000 original closed steps required')
        first_error=first_loaded=first_contact=None; peak=0.; matches=0; start=original_window[0]['simulation_time_sec']
        baseline_max_q=baseline_max_v=0.
        for index,row in enumerate(rows,1):
            need(row['local_step']==index,'closed trace local step differs')
            finite_vector(row['qpos'],15,'closed qpos');finite_vector(row['qvel'],14,'closed qvel');finite_vector(row['ctrl'],8,'closed ctrl')
            stamp=row['simulation_time_sec'];need(type(stamp) in (float,int) and math.isfinite(stamp),'invalid physical clock')
            previous=start if index==1 else rows[index-2]['simulation_time_sec']
            need(abs((stamp-previous)-.002)<=1e-12,'closed trace does not advance in 2ms physical steps')
            need(row['source_elapsed_from_checkpoint_sec']==stamp-start,'physical elapsed time differs')
            error=max(abs(row['qpos'][6]-row['ctrl'][6]),abs(row['qpos'][7]-row['ctrl'][7]))
            need(error==row['finger_error_m'],'finger error does not match actual qpos/ctrl')
            peak=max(peak,error)
            if error>threshold and first_error is None: first_error=row
            contact=row['contact']; okay,failure=loaded(contact)
            need(row.get('independent_loaded_geometry_failure')==failure,'saved original per-row loaded verdict differs')
            if okay and first_loaded is None:first_loaded=row
            cl=contact['classification']
            if (cl['left_contact'] or cl['right_contact']) and first_contact is None:first_contact=row
            if original['name']==baseline_case and index<=131:
                expected=original_window[index]; state=expected['state']
                need(stamp==expected['simulation_time_sec'] and row['ctrl']==state[44:52],'baseline original time/ctrl differ')
                dq=max(abs(a-b) for a,b in zip(row['qpos'],state[1:16]));dv=max(abs(a-b) for a,b in zip(row['qvel'],state[16:30]))
                need(dq<=1e-12 and dv<=1e-11,'baseline original full state differs')
                baseline_max_q=max(baseline_max_q,dq);baseline_max_v=max(baseline_max_v,dv);matches+=1
        need(peak==original['maximum_finger_error_m'],'original peak finger error differs')
        first_record_matches(original['first_1mm_crossing'],first_error,'first 1mm')
        first_record_matches(original['first_loaded_contact'],first_loaded,'first loaded')
        first_record_matches(original['first_any_finger_contact'],first_contact,'first finger contact')
        need(original['final_contact']==rows[-1]['contact'],'original final contact differs')
        final_loaded,final_failure=loaded(rows[-1]['contact'])
        need(final_failure==original['final_loaded_geometry_failure'],'original final loaded verdict differs')
        need(original['strict_engineering_finger_tracking_passed']==(first_error is None),'original strict threshold outcome differs')
        need(matches==original['baseline_matched_steps']==(131 if original['name']==baseline_case else 0),'baseline comparison coverage differs')
        if 'expected_loaded' in original:
            need(original['final_loaded_observed']==final_loaded,'control final loaded result differs')
            need(original['expected_contact_outcome_observed']==(final_loaded==original['expected_loaded']),'control positive/negative result differs')
        receipt['cases'].append(dict(name=original['name'],original_trace=old,closed_trace=closed_ref,
            **proof,actual_rows=1000,baseline_matched_steps=matches,baseline_max_qpos_abs=baseline_max_q,
            baseline_max_qvel_abs=baseline_max_v,first_loaded_step=first_loaded['local_step'] if first_loaded else None,
            final_loaded=final_loaded,peak_error_m=peak,first_1mm_step=first_error['local_step'] if first_error else None,
            final_contact_matches_original=True,original_complete_file_reference_valid=proof['original_digest_matches_complete_closed_file'],
            original_prefix_complete_lines=data[:proof['original_prefix_bytes']].count(b'\n')))
    need(sum(case['actual_rows'] for case in receipt['cases'])==result['total_physical_steps'],'original total physical rows differ')
    return receipt


def verify_unchanged():
    for path,before in SEEN.items():need(identity(path)==before,'read evidence/source identity changed: '+path)


def main():
    started=time.monotonic()
    storage,binding=_storage(OUT,'ssd')
    targets=[C/'finger_response_r1261/sealing_receipt.json',C/'finger_policy_controls_r1266/sealing_receipt.json']
    for target in targets:_storage(target,'ssd')
    frozen_data,frozen_ref=raw(C/'source_manifest_r1263.json');frozen=json.loads(frozen_data)
    # The current frozen source stays exactly R1263. Historical R1260 imports
    # are additionally checked against their own original import audit above.
    for path,digest in frozen['canonical_source_sha256'].items():source_file(path,digest)
    receipts=[study('finger_response_r1261','source_manifest_r1260.json','simulation_validation.finger_response_diagnostic',
                    'A_original_50Hz_08sec',['A_original_50Hz_08sec','B_cadence_500Hz_08sec','C_duration_50Hz_16sec']),
              study('finger_policy_controls_r1266','source_manifest_r1263.json','simulation_validation.finger_policy_controls',
                    'P_original_positive',['W_withheld_box28_yaw5_open45','N_no_actuation_open50','N_displaced_target_y010','P_original_positive'])]
    verify_unchanged();storage.validate(C,expected=binding)
    # All seven proofs and semantic checks have passed before creating any
    # new evidence. No source log, trace, result or isolation file is written.
    OUT.mkdir();refs=[]
    for target,receipt in zip(targets,receipts):
        verify_unchanged();receipt['storage_binding']=binding
        refs.append(write_new(target,receipt))
    verify_unchanged()
    summary=dict(schema=1,kind='finger_trace_sealing_summary_v1',evidence_binding_only=True,all_cases_passed=True,
        current_frozen_source=frozen_ref,verifier=reference(__file__),receipts=refs,
        total_studies=2,total_cases=7,total_closed_rows=7000,physical_trial_repeated=False,new_mj_step_calls=0,
        original_results_modified=False,original_traces_modified=False,original_sources_modified=False,
        before_after_identity_unchanged=True,verified_input_file_count=len(SEEN),wall_sec=time.monotonic()-started,
        storage_binding=binding,simulation_phase_success=None,qualification_passed=None,full_task_success=None)
    write_new(OUT/'results.json',summary);storage.validate(OUT,expected=binding)
    print(json.dumps(dict(all_cases_passed=True,receipts=refs,new_mj_step_calls=0,wall_sec=summary['wall_sec']),ensure_ascii=False))


if __name__=='__main__':main()
