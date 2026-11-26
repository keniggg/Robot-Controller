"""Read observed native event ledgers across phases, including any separately extracted replay."""
import argparse
from collections import Counter
import hashlib,json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
def read(p):
    return json.loads(p.read_bytes())
def unique(pattern):
    items=list(ROOT.glob(pattern))
    if len(items)!=1:
        raise ValueError(f'{pattern}: {len(items)} matching records')
    return items[0]
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def summarize(recheck=None):
    probe_path=unique('build/probe_*/receipt.json')
    real_path=unique('build/compile_*/receipt.json')
    archive=read(ROOT/'build/closed_audit.json')
    probe,real=read(probe_path),read(real_path)
    assert probe['known_loaded_model_calls']==0 and probe['status']=='PASS'
    assert real['status']=='PASS' and real['temporary_step_entries_admitted']==real['temporary_step_returns']==1
    counts=Counter(archive['actual_compiler_active_calls'])
    captures=[ROOT/'qualification/primary',ROOT/'qualification/operator_got']
    if recheck:
        captures.append(recheck)
    rows=[]
    distinct=set()
    import csv
    for p in captures:
        ledger=read(p/'call_counts.json')
        assert ledger['normal_exit'] and ledger['returncode']==0 and digest(p/'calls.jsonl')==ledger['events_sha256']
        actual=Counter()
        for line in (p/'calls.jsonl').read_bytes().splitlines():
            ev=json.loads(line)
            if ev['kind']=='entry':
                actual[ev['name']]+=1
        assert dict(actual)==ledger['entries']
        assert actual['mj_loadModel']==actual['mj_forward']==1 and actual['mj_loadXML']==actual['mj_step']==0
        assert actual['fcl_distance']==actual['fcl_collide']==85
        assert (p/'state_before.bin').read_bytes()==(p/'state_after.bin').read_bytes()==(ROOT/'validators/basis/initial.bin').read_bytes()
        with (p/'fcl_native.csv').open(newline='') as f:
            rr=list(csv.DictReader(f))
        pairset={(r['i'],r['j']) for r in rr}
        assert len(pairset)==len(rr)==85
        if distinct:
            assert pairset==distinct
        distinct=pairset
        rows.append(dict(scope=p.name,native_evidence_sha256=ledger['events_sha256'],calls=dict(actual)))
        counts.update(actual)
    sw=read(ROOT/'checks/control_record/receipt.json')
    assert sw['software_crash_exit']==86 and sw['second_claim_refused']
    return dict(model_sha256=digest(ROOT/'model/new_stop_bench.mjb'),includes_archive_replay=bool(recheck),
        native_build_receipt_sha256=digest(real_path),native_compiler_calls=archive['actual_compiler_active_calls'],static_observation_phases=rows,
        total_xml_compile=counts['CxxCompile'],total_trycompile=counts['TryCompile'],total_top_level_mj_step=counts['mj_step'],
        temporary_integrations=real['temporary_step_returns'],formal_main_integrations=0,
        nested_forwardSkip=counts['mj_forwardSkip'],nested_fwdPosition=counts['mj_fwdPosition'],nested_implicit=counts['mj_implicitSkip'],
        total_explicit_mj_forward=counts['mj_forward'],total_mjb_file_load=counts['mj_loadModel'],
        total_private_state_restore_operations=counts['mj_setState'],ctrl_values_per_restore=8,
        total_static_fcl_pair_evaluations=counts['fcl_distance'],total_distinct_required_pairs=len(distinct),
        fcl_native_collide=counts['fcl_collide'],fcl_native_distance=counts['fcl_distance'],
        no_model_environment_probes=1,software_no_motion_owner_and_crash_casesets=sw['software_fixtures'],
        formal_trials=0,hardware=0,actuator_dispatch=sw['dispatch'],method_B_motion=0,RGBD=0,YOLO=0,M0_M6='HOLD')
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--independent-capture',type=Path); parser.add_argument('--output',required=True,type=Path)
    a=parser.parse_args()
    data=summarize(a.independent_capture)
    with a.output.open('x') as out:
        json.dump(data,out,ensure_ascii=False,indent=2);out.write('\n')
