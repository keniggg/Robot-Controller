"""Native command-line boundary. This release has zero authority. No option or environment switch enables motion."""
import argparse
import json
import os
from pathlib import Path
from authorization.ticket import Blocked, NATIVE_DOMAIN, require, sha, verify
from one_shot_executor.transaction import ROOT, ParentLease, execute_once, inputs

NATIVE_BUDGET=0
NATIVE_PUBLIC_KEY=None
NATIVE_TRIAL=None
LEDGER=Path('/var/lib/robot-controller/sim-vt-robust-06g/ledger')


def production_policy(ticket):
    # Independent authority must issue a separately reviewed release and ticket.
    require(NATIVE_BUDGET==1,'ZERO_NATIVE_BUDGET')
    require(NATIVE_PUBLIC_KEY is not None and NATIVE_TRIAL,'NO_TRUST_ANCHOR')
    # This detached manifest is finalized after compiling; the authority signs its hash in the ticket.
    # A binary can therefore appear in the manifest without any self-hash cycle.
    manifest=Path('/etc/robot-controller/sim-vt-robust-06g/approved_release_files.json')
    manifest_bytes=manifest.read_bytes()
    bundle_hash=sha(manifest_bytes)
    import time
    verify(ticket,NATIVE_PUBLIC_KEY,NATIVE_DOMAIN,NATIVE_TRIAL,inputs()['identities'],bundle_hash,time.time_ns())
    entries=json.loads(manifest_bytes)
    required={'one_shot_executor/transaction.py','one_shot_executor/release.py',
              'one_shot_executor/parent_watch.py','crash_protection/ledger.py','authorization/ticket.py',
              'post_step_audit/check.py','source_inputs/freeze.json','one_shot_executor/native/backend.py',
              'one_shot_executor/native/native_zero.so','one_shot_executor/native/build_receipt.json'}
    require(isinstance(entries,dict) and required.issubset(entries) and
            any(p.startswith('one_shot_executor/native/') and p.endswith('.so') for p in entries),
            'INCOMPLETE_RELEASE_MANIFEST')
    for rel,expected in entries.items():
        target=(ROOT/rel).resolve()
        require(ROOT in target.parents and target.is_file() and sha(target.read_bytes())==expected,
                'RELEASE_FILE_HASH')
    return bundle_hash


def main(argv=None):
    parser=argparse.ArgumentParser(description='SIM-VT-ROBUST-06G offline release status / one-shot worker')
    parser.add_argument('--ticket',type=Path)
    args=parser.parse_args(argv)
    if not args.ticket:
        print(json.dumps({'native_budget':NATIVE_BUDGET,'native_mj_step_calls':0,
                          'authorization_issued':False,'status':'ZERO_BUDGET'}))
        return 0
    try:
        # Check compiled policy before opening any ticket or loading any simulation code.
        require(NATIVE_BUDGET==1,'ZERO_NATIVE_BUDGET')
        ticket=json.loads(args.ticket.read_bytes())
        bundle_hash=production_policy(ticket)
        from one_shot_executor.parent_watch import verify_parent_process
        verify_parent_process()
        parent=ParentLease(os.getppid(),arm_kernel=True)
        from one_shot_executor.native.backend import NativeBackend
        b=NativeBackend()
        try:
            execute_once(b,parent,LEDGER,NATIVE_TRIAL,ticket,NATIVE_PUBLIC_KEY,bundle_hash,'NATIVE')
        finally:
            b.close()
        return 0
    except (Blocked,OSError,ValueError) as exc:
        print(json.dumps({'status':'BLOCKED','reason':str(exc),'automatic_retry':False}))
        return 4


if __name__=='__main__':
    raise SystemExit(main())
