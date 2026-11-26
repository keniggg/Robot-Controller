"""Cross-check the raw no-model transaction, before writing link indices and zero-execution facts."""
from pathlib import Path
import json,csv,sys,hashlib
import sqlite3
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/"audit"))
from assemble import get,save,table,writecsv,sha
def main():
    rel="integration/qualification/normal/"
    p=get(rel+"parent_result.json")
    rows=[json.loads(s) for s in (R/(rel+"integration.jsonl")).read_text().splitlines()]
    times=[r["mono_ns"] for r in rows]
    assert all(b>=a for a,b in zip(times,times[1:]))
    desired="IDENTITY_VERIFIED EXTERNAL_CHALLENGE EXTERNAL_BUDGET_RESERVED REQUEST BUDGET_RESERVED PREPARED PARENT_ACK FINAL_CHECK GRANT COUNTER_ARMED NO_MODEL_FIXTURE_ENTRY_GATE STEP_ENTRY STEP_RETURN STOP FINAL_RECONCILIATION COMPLETED EXIT".split()
    seq=[r for r in rows if r["kind"] in desired];assert [r["kind"] for r in seq]==desired
    claim=get(rel+"external_reservation.json");b=seq[0]["binding"]
    assert all(row["binding"]==b for row in rows) and all(claim[k]==v for k,v in b.items())
    assert b["process_identity"]["host_pid"]==p["child"]["host_pid"] and b["process_identity"]["start_ticks"]==p["child"]["start_ticks"]
    assert all(row["external_sequence"] is None for row in seq[:2])
    assert all(row["external_sequence"]==claim["sequence"] and row["reservation_hash"]==claim["current_event_hash"] for row in seq[2:])
    assert len({p["child"]["host_pid"],p["observer"]["pid"],p["parent"]["host_pid"]})==3
    z=p["counter_result"]; assert (z['child_proofs_verified'],z['admitted_entries'],z['normal_returns'],z['positive_sdk_mode'])==(2,1,1,False)
    local=sorted((R/rel/"ledger").rglob("*.committed.json"));assert len(local)==11
    def files(names):return [{"path":n,"sha256":sha(n)} for n in names]
    src=files([rel+"integration.jsonl",rel+"parent_result.json",rel+"external_reservation.json","integration/bound_supervisor.py","integration/accepted_timeline.csv"])
    save("parent_supervisor/TRANSACTION.json",dict(processes={n:p[n] for n in ("parent","child","observer")},raw=src,external_sequence=claim["sequence"],
           external_receipt_hash=claim["current_event_hash"],stage_order=desired,events_measured=len(rows),
           monotonic_duration_ms=(times[-1]-times[0])/1e6,
           before_reservation="request identity and challenge head only; reserved sequence is assigned on external commit"))
    save("persistent_ledger/TRANSACTION.json",dict(signed_local_commit_count=len(local),raw=files([f.relative_to(R).as_posix() for f in local]),external_reservation=src[2],effective_formal_budget=0))
    save("observer/LOCAL_OBSERVER.json",dict(owner=p["observer"],evidence=files([rel+"witness/witness.sqlite",rel+"counter/observer_receipt.json",rel+"counter/protocol.jsonl"]),independent_process=True,independent_guest=False))
    save("counter_integration/NO_MODEL.json",dict(fixture=z,SDK_calls_verified_live_here=False,raw=files([rel+"counter/callback_receipt.json",rel+"counter/edge_journal.jsonl","sdk_coverage/static_evidence.json"])))
    budgets="xml_loads xml_compiles true_TryCompile actual_mj_step generated_MJB formal_primary_steps formal_physical_trials robot_motion actuator_dispatch hardware_connections rgbd_exposures yolo_forwards formal_authorizations".split()
    current=[get(f.relative_to(R)) for f in (R/"integration").rglob("parent_result.json")]
    assert all(r["real_xml"]==0 and r["real_steps"]==0 and r["formal_grant"]==0 for r in current)
    save("audit/SCOPE.json",dict(scope="This version only, static reading and isolated no-model software fixtures",
        real_counts=dict.fromkeys(budgets,0),parent_process_receipts=len(current),counter_module="no-model backend",
        observations="Physical counts describe this task. 06H historical whole-process count is distinct. The 23 SDK registrations originated in 03.",
        production_budget=0,M0_M6="HOLD"))
if __name__=="__main__":main()
