"""The only public entry: check-only. It cannot launch a real recorder."""
import sys
sys.excepthook=sys.__excepthook__
sys.dont_write_bytecode=True
from pathlib import Path
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'tools'),str(ROOT/'src')]
import offline_guard
offline_guard.install(ROOT/'runs')
import argparse,json,os
from preflight import validate
from research_paths import checked_output,no_alias
def main():
    parser=argparse.ArgumentParser(description='Independent paper pilot preparation; no external access or capture')
    parser.add_argument('--check-only',action='store_true',required=True)
    parser.add_argument('--plan',default=str(ROOT/'config/pilot.pending.json'))
    parser.add_argument('--contract',default=str(ROOT/'config/context_contract.pending.json'))
    parser.add_argument('--evidence',default=str(ROOT/'config/real_evidence.UNKNOWN.json'))
    parser.add_argument('--output',help='optional new JSON under this followup runs; default stdout only')
    args=parser.parse_args()
    def read(p):
        path=no_alias(p)
        if ROOT not in path.parents:raise ValueError('explicit input must be within this preparation copy')
        return json.loads(path.read_text())
    result=validate(read(args.plan),read(args.contract),read(args.evidence))
    text=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
    if args.output:
        out=checked_output(args.output)
        with out.open('x') as f:f.write(text)
    print(text,end='')
    return 2 if result['preparation_contract_status']=='fail' else 3
if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,OSError,KeyError,TypeError) as exc:
        print(json.dumps(dict(status='refused',error=type(exc).__name__+': '+str(exc),external_actions=0)),file=sys.stderr)
        sys.exit(78)
