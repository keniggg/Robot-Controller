"""06G-compatible process-bound durable nonce/consumption receipt. Written by the actual single worker."""
import os
import time
from pathlib import Path
from persistent_ledger.store import append_once


def consume(row,ctx,p):
    root=row.parents[1]
    append_once(root/'by_nonce'/p['nonce'],dict(trial_id=ctx['trial_id'],ticket_sha256=p['ticket_sha256']))
    ticks=int(Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()[19])
    receipt=dict(trial_id=ctx['trial_id'],ticket_sha256=p['ticket_sha256'],receipt_nonce=p['nonce'],
                 identities=p['identities'],pre_state_sha256=p['state_sha256'],bundle_hash=ctx['bundle_hash'],
                 step_count=1,step_size=.002,reference_index=0,spent=True,mode=ctx['mode'],
                 pid=os.getpid(),process_start_ticks=ticks,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                 consumed_utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),ledger_abspath=str(root))
    append_once(row/'CONSUMED.json',receipt)
