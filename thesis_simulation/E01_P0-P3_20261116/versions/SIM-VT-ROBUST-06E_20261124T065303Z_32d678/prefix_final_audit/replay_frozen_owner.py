"""Use the original EightAxisOwner for all legal STOP orderings on archived mathematical feedback."""
from pathlib import Path
import sys,os,time,importlib.util
from multiprocessing import Pool
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    for name in ('prefix_coverage/replay.py','supervisor_integration/finite_hold.py','supervisor_integration/validated_feedback.py','settling_criteria/common.py',
            'settling_criteria/policy.json','prefix_coverage/raw_subcases.jsonl'):source(D,name)
    for name in ('source/stop_owner.py','source/stop_owner_adapter.py'):source(P,name)
    spec=importlib.util.spec_from_file_location('replay_06D',source(D,'prefix_coverage/replay.py'))
    m=importlib.util.module_from_spec(spec);sys.modules[spec.name]=m;spec.loader.exec_module(m)
    m.prepare();start=time.monotonic()
    hashes=read(source(C,'geometry_binding/binding.json'))
    assert m.ids['controller_hash']==hashes['controller_hash'] and m.ids['policy_hash']==digest(D/'settling_criteria/policy.json')
    args=[(i,offset) for i in range(493) for offset in (0,1)]
    with Pool(3) as pool:
        actual=pool.map(m.one,args,chunksize=12)
    old=[json.loads(s) for s in source(D,'prefix_coverage/raw_subcases.jsonl').read_bytes().splitlines()]
    assert len(actual)==986 and actual==old
    # Keep a new event digest per branch; no d/dt values or inferred time events are synthesized.
    out=[]
    for row in actual:
        out.append(dict(branch_index=row['branch_index'],prefix=row['request_after_row'],pending_reference=row['inflight_reference'],
           last_reference_row=row['last_reference_row'],freeze_offset=row['freeze_native_offset'],freeze_source_boundary=row['freeze_source_boundary'],
           arm_dwell_boundary=row['arm_dwell_boundary'],finger_dwell_boundary=row['finger_dwell_boundary'],hold_start_boundary=row['hold_start_boundary'],
           diagnostic_end_boundary=row['diagnostic_end_boundary'],owner_end_hold_boundary=row['owner_end_hold_boundary'],
           latched=row['latched_through_last_boundary'],fenced=row['stale_ticket_rejected'],result=row['conditional_result'],
           event_row_sha256=hashlib.sha256(json.dumps(row,sort_keys=True,separators=(',',':')).encode()).hexdigest()))
    csvtable('prefix_final_audit/owner_events.csv',out)
    stamp('prefix_final_audit/owner_receipt.json',dict(replayed=len(actual),all_matched_frozen_events=True,workers=3,
          computation_wall_s=time.monotonic()-start,source_event_sha256=digest(D/'prefix_coverage/raw_subcases.jsonl'),
          rebuilt_event_table_sha256=digest(ROOT/'prefix_final_audit/owner_events.csv'),controller=hashes['controller_hash'],
          owner_sha256=digest(P/'source/stop_owner.py'),policy_sha256=digest(D/'settling_criteria/policy.json'),native_steps=0,actuator_dispatches=0,
          wall_clock_semantics='test clocks to exercise original software. Simulated time derived from frozen state edges. No measured wall guarantee.'))
    print('986 original-owner event rows rebuilt and compared')
if __name__=='__main__':main()
