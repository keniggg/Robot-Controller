"""Parent-owned physical application deadline plus an independent host watchdog.

The predictor never advances this clock. Atomic snapshots contain only the
world owner's existing source time. Default prediction requests use no channel.
"""
import json
import fcntl
import math
import mmap
import os
from pathlib import Path
import struct
import time

from .evidence import checked_path, digest, reference, write_new

KIND = 'parent_physics_prediction_deadline_v1'
RESOURCE_LIMIT_SEC = 120.
HEARTBEAT_LIMIT_SEC = 1.
CHANNEL_FORMAT = 'locked_shared_memory_clock_v1'
FIELDS = struct.Struct('<QQQ')  # sequence, physical source, producer host time
HEADER_BYTES = 32


def locked(fd, operation):
    """Bound lock waiting by the same real heartbeat limit; no busy loop."""
    end=time.monotonic()+HEARTBEAT_LIMIT_SEC
    while True:
        try:
            fcntl.flock(fd,operation|fcntl.LOCK_NB)
            return
        except BlockingIOError:
            if time.monotonic()>=end:raise ValueError('prediction clock lock heartbeat stalled')
            time.sleep(.0001)


def positive(value):
    if type(value) is not int or value <= 0:
        raise ValueError('positive integer clock evidence required')
    return value


def validate_contract(c):
    if c['kind'] != KIND or not isinstance(c['plan_id'], str) or not c['plan_id']:
        raise ValueError('bound physical prediction contract required')
    if c.get('channel_format') != CHANNEL_FORMAT:
        raise ValueError('bound readonly shared clock format required')
    binding = c['binding']
    if set(binding) != {'source_epoch_ns', 'monotonic_origin_ns'}:
        raise ValueError('shared task clock binding required')
    for v in binding.values(): positive(v)
    start, end = positive(c['source_start_ns']), positive(c['source_deadline_ns'])
    timeout = c['timeout_sec']
    if (type(timeout) not in (int, float) or not math.isfinite(timeout)
            or not 0 < timeout <= 120 or start < binding['source_epoch_ns']
            or end-start != round(timeout*1e9)):
        raise ValueError('original numeric application deadline changed')
    wall_start = positive(c['resource_start_ns'])
    wall_end = positive(c['resource_deadline_ns'])
    if not 0 < wall_end-wall_start <= round(RESOURCE_LIMIT_SEC*1e9):
        raise ValueError('finite real prediction watchdog required')
    if len(c['payload_digest']) != 64:
        raise ValueError('original payload digest required')


def validate_sample(c, row, contract_sha256, observed_ns):
    if row['contract_sha256'] != contract_sha256:
        raise ValueError('prediction clock owner changed')
    positive(row['sequence']); positive(row['source_ns']); positive(row['producer_monotonic_ns'])
    if row['source_ns'] < c['source_start_ns']:
        raise ValueError('prediction source clock regressed before request')
    age = observed_ns-row['producer_monotonic_ns']
    if not 0 <= age <= round(HEARTBEAT_LIMIT_SEC*1e9):
        raise ValueError('prediction source clock heartbeat stale or future')


class Publisher:
    def __init__(self, output, task_clock, timeout_sec, resource_deadline_ns, payload,
                 source_deadline_ns=None):
        from .task_clock import TaskClock
        if os.environ.get('INTEGRATED_SANDBOX') != '1' or not isinstance(task_clock, TaskClock):
            raise ValueError('actual isolated task clock required')
        self.output = Path(output); self.output.mkdir()
        self.clock = task_clock; self.sequence = 0; self.previous_source = None
        start = task_clock.now_ns()
        if source_deadline_ns is None:
            source_deadline_ns=start+round(timeout_sec*1e9)
        if not start < source_deadline_ns <= start+round(timeout_sec*1e9):
            raise ValueError('physical request transmission cannot renew its budget')
        timeout_sec=(source_deadline_ns-start)/1e9
        self.contract = dict(kind=KIND, channel_format=CHANNEL_FORMAT,
            binding=dict(task_clock.binding), plan_id=payload['plan_id'],
            payload_digest=digest(payload), source_start_ns=start,
            source_deadline_ns=source_deadline_ns, timeout_sec=timeout_sec,
            resource_start_ns=time.monotonic_ns(), resource_deadline_ns=resource_deadline_ns)
        validate_contract(self.contract)
        self.ref = write_new(self.output/'contract.json', self.contract)
        self.fd=os.open(str(self.output/'clock.bin'),os.O_CREAT|os.O_EXCL|os.O_RDWR,0o600)
        os.ftruncate(self.fd,HEADER_BYTES+FIELDS.size)
        self.mapping=mmap.mmap(self.fd,HEADER_BYTES+FIELDS.size,access=mmap.ACCESS_WRITE)
        self.mapping[:HEADER_BYTES]=bytes.fromhex(self.ref['sha256'])
        self.log = (self.output/'samples.jsonl').open('x', buffering=1)
        self.publish()

    def publish(self):
        now = self.clock.now_ns()
        if self.previous_source is not None and now < self.previous_source:
            raise ValueError('actual parent source clock regressed')
        self.sequence += 1; self.previous_source = now
        row = dict(contract_sha256=self.ref['sha256'], sequence=self.sequence,
                   source_ns=now, producer_monotonic_ns=time.monotonic_ns())
        validate_sample(self.contract, row, self.ref['sha256'], time.monotonic_ns())
        locked(self.fd,fcntl.LOCK_EX)
        try:
            self.mapping[HEADER_BYTES:]=FIELDS.pack(row['sequence'],row['source_ns'],row['producer_monotonic_ns'])
        finally:fcntl.flock(self.fd,fcntl.LOCK_UN)
        # These JSON files remain readable diagnostics. Per-step validation
        # reads only the already opened, readonly mapping under a shared lock.
        raw = json.dumps(row, allow_nan=False)
        temporary = self.output/'next.json'; temporary.write_text(raw)
        os.replace(temporary, self.output/'current.json')
        self.log.write(raw+'\n')
        return row

    def close(self):
        self.log.close();self.mapping.close();os.close(self.fd)


class Reader:
    def __init__(self, contract_ref):
        self.ref = dict(contract_ref); self.path = checked_path(self.ref)
        self.contract = json.loads(self.path.read_bytes()); validate_contract(self.contract)
        self.previous = None
        self.fd=os.open(str(self.path.parent/'clock.bin'),os.O_RDONLY)
        if os.fstat(self.fd).st_size!=HEADER_BYTES+FIELDS.size:
            os.close(self.fd);self.fd=None
            raise ValueError('prediction clock shared record size changed')
        self.mapping=mmap.mmap(self.fd,HEADER_BYTES+FIELDS.size,access=mmap.ACCESS_READ)
        self.sample()

    def sample(self):
        locked(self.fd,fcntl.LOCK_SH)
        try:raw=self.mapping[:]
        finally:fcntl.flock(self.fd,fcntl.LOCK_UN)
        sequence,source,producer=FIELDS.unpack(raw[HEADER_BYTES:])
        row=dict(contract_sha256=raw[:HEADER_BYTES].hex(),sequence=sequence,
                 source_ns=source,producer_monotonic_ns=producer)
        validate_sample(self.contract, row, self.ref['sha256'], time.monotonic_ns())
        if self.previous is not None and any(row[k] < self.previous[k] for k in
                ('sequence', 'source_ns', 'producer_monotonic_ns')):
            raise ValueError('prediction source clock update regressed')
        self.previous = row
        return row

    def close(self):
        mapping=getattr(self,'mapping',None)
        if mapping is not None:mapping.close();self.mapping=None
        fd=getattr(self,'fd',None)
        if fd is not None:os.close(fd);self.fd=None

    def __del__(self):self.close()

    def expired(self):
        row = self.sample()
        return (row['source_ns'] >= self.contract['source_deadline_ns']
                or time.monotonic_ns() >= self.contract['resource_deadline_ns'])

    def receipt(self):
        row = self.sample()
        return dict(kind=KIND, contract=self.ref, sample=row, observed_monotonic_ns=time.monotonic_ns())


def validate_receipt(evidence, *, plan_id, timeout_sec, wall_sec):
    if evidence['kind'] != KIND:
        raise ValueError('explicit physical application deadline evidence required')
    c = json.loads(checked_path(evidence['contract']).read_bytes()); validate_contract(c)
    observed = positive(evidence['observed_monotonic_ns'])
    validate_sample(c, evidence['sample'], evidence['contract']['sha256'], observed)
    if c['plan_id'] != plan_id or c['timeout_sec'] != timeout_sec:
        raise ValueError('prediction plan or application budget changed')
    if evidence['sample']['source_ns'] >= c['source_deadline_ns']:
        raise ValueError('physical application prediction deadline exceeded')
    if (observed >= c['resource_deadline_ns'] or not math.isfinite(wall_sec)
            or not 0 <= wall_sec <= (observed-c['resource_start_ns'])/1e9+1e-6):
        raise ValueError('real prediction resource watchdog exceeded')
    return True
