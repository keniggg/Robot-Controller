"""Candidate status or separately provisioned, trial-bound one-shot. No issuance or automatic attempt."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from release_candidate.driver_native import approved,LEDGER,EDGE
from parent_child_handshake.supervisor import supervisor

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--externally-issued-ticket',type=Path)
    args=p.parse_args()
    if args.externally_issued_ticket is None:
        print(json.dumps({'candidate_capacity':1,'dt':.002,'provisioning_or_execution_attempted':False,'actual_calls':0}))
        return 0
    try:
        trial,digest,issuer=approved()
        ticket=json.loads(args.externally_issued_ticket.read_bytes())
        ctx=dict(mode='NATIVE',trial_id=trial,bundle_hash=digest,issuer_public_hex=issuer.hex(),ticket=ticket,
                 fault=None,edge_id=EDGE,ledger_dir=str(LEDGER),witness_dir=str(LEDGER),
                 attempt_dir=str(LEDGER/'by_trial'/trial))
        result=supervisor(ctx)
        print(json.dumps(result))
        return 0 if result['status']=='COMPLETED_NATIVE' else 4
    except Exception as exc:
        print(json.dumps({'status':'BLOCKED','reason':str(exc),'retry':False}));return 4

if __name__=='__main__':sys.exit(main())
