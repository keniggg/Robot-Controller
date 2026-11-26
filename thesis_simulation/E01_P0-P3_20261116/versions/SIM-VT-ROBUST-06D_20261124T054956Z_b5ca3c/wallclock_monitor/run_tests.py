"""Supervise a fixed no-physics worker and report measured clock domains separately."""
import argparse, math, os, platform, tempfile, time
from pathlib import Path
from monitor import monitor,HERE,ROOT,CONFIG
from io06d import sha,put,table,verified
def measure(directory):
    cases=[]
    for case in CONFIG['cases']:
        count=CONFIG['normal_rounds'] if case=='normal' else 1
        row=monitor(case,count,directory/(case+'.jsonl'))
        assert row['retries']==0 and row['confirmed_exit'] and row['pid']!=row['monitor_pid'],row
        if case=='normal':assert row['status']=='COMPLETED' and len(row['events'])==count,row
        else:
            assert row['status']=='FAULT' and not row['events'],row
            if case=='hang':assert 'SIGKILL' in row['signals'] and row['returncode']<0,row
            if case=='late_freeze':assert row['reason']=='wall_deadline',row
            if case=='wrong_sequence':assert row['reason']=='sequence_mismatch',row
            if case=='journal_fault':assert row['reason']=='journal_write_failed',row
            if case=='silent_success':assert row['reason']=='early_eof',row
        cases.append(row)
    ordered=cases[0]['events']
    parts=[('pipe_to_reader','published_ns','received_ns'),('receipt_to_owner_request','received_ns','requested_ns'),
        ('owner_request_to_accept','requested_ns','accepted_ns'),('owner_accept_to_freeze','accepted_ns','frozen_ns'),
        ('freeze_to_fsync_return','frozen_ns','persisted_ns'),('fsync_to_parent_receipt','persisted_ns','consumed_ns'),
        ('publish_to_freeze','published_ns','frozen_ns'),('publish_to_durable_receipt','published_ns','consumed_ns')]
    stats=[]
    for name,a,b in parts:
        values=sorted((r[b]-r[a])/1000. for r in ordered)
        def q(p):return values[math.ceil(len(values)*p)-1]
        stats.append(dict(segment=name,unit='us',n=len(values),min=values[0],p50=q(.50),p95=q(.95),p99=q(.99),max_us=values[-1],worst_case_bound_us=None))
    return cases,stats
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--archive',action='store_true');args=ap.parse_args()
    if args.archive:
        dest=HERE/'software_journals';dest.mkdir()
        result,stats=measure(dest)
        sched=Path('/boot/config-'+platform.release())
        lines=[s for s in sched.read_text().splitlines() if s.startswith('CONFIG_PREEMPT') and s.endswith('=y')] if sched.exists() else []
        put('wallclock_monitor/receipt.json',dict(scope='zero-motion synthetic requests in separate Linux processes, same boot; no physics',configuration_hash=sha(HERE/'protocol.json'),program_sha256=sha(HERE/'monitor.py'),
            kernel=platform.release(),preemption_config=lines,policy=os.sched_getscheduler(0),clock=time.get_clock_info('monotonic').implementation,
            boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),parent_source_06A=sha(verified('A','admission/wall_watchdog.py')),
            observed_cases=[{k:v for k,v in r.items() if k!='events'} for r in result],n_requests=len(result[0]['events']),
            retries=0,source_step_all_zero=True,operational_worst_wall_s=None,exit_worst_wall_s=None,
            finite_simulation_effect='worker has no integrator; no reference commit; no steps as wall time passes',
            actual_physical_stops=0,physical_steps=0))
        table('wallclock_monitor/timestamps.csv',result[0]['events']);table('wallclock_monitor/latency_quantiles.csv',stats)
    else:
        with tempfile.TemporaryDirectory() as td:
            result,stats=measure(Path(td))
    print([(r['case'],r['status'],r['reason']) for r in result]);print(stats[-2:])
