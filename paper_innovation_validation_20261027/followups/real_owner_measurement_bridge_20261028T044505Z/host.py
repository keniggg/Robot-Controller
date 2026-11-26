"""Public file-only entry and importable real owner host API.
For an authorized live process call research_host.bind_live(existing_owner,...).
This CLI deliberately does not manufacture an SDK owner or an approval.
"""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tools')]
import offline_guard
offline_guard.install(ROOT/'runs')
import argparse,json
from bridge_contract import check_plan
def main():
    p=argparse.ArgumentParser();p.add_argument('--check-only',action='store_true',required=True);p.add_argument('--config',default=str(ROOT/'config/live.defaults.json'))
    args=p.parse_args();result=check_plan(json.loads(Path(args.config).read_text()))
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result['structurally_valid'] else 2
if __name__=='__main__':
    try:sys.exit(main())
    except (ValueError,OSError) as exc:print(type(exc).__name__+': '+str(exc),file=sys.stderr);sys.exit(78)
