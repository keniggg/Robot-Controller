"""Append-only one-edge journal on local, non-rollback storage; fsync failures always fail closed."""
import fcntl
import json
import os
import time
from pathlib import Path
from authorization.ticket import Blocked, canonical, require, sha


def sync_directory(path):
    fd = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def put(path, data):
    if not isinstance(data,bytes):
        data = canonical(data) + b'\n'
    fd = os.open(str(path),os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,'wb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    sync_directory(path.parent)
    return sha(data)


def make_dir(path):
    path.mkdir(mode=0o700)
    sync_directory(path.parent)


def journal_rows(path):
    prev = '0'*64
    rows = []
    for line in path.read_bytes().splitlines(keepends=True):
        require(line.endswith(b'\n'), 'JOURNAL_TRUNCATED')
        row = json.loads(line)
        digest = row.pop('sha256')
        require(digest==sha(canonical(row)) and row['previous_sha256']==prev and
                row['seq']==len(rows) and (not rows or row['monotonic_ns']>=rows[-1]['monotonic_ns']),
                'JOURNAL_CHAIN_INVALID')
        row['sha256']=digest
        rows.append(row)
        prev=digest
    return rows


class Journal:
    def __init__(self, folder, trial, mode):
        self.path=folder/'events.jsonl'
        put(self.path,b'')
        self.trial,self.mode=trial,mode
        self.count=0
        self.last='0'*64

    def append(self,event,**payload):
        row=dict(payload,seq=self.count,event=event,monotonic_ns=time.monotonic_ns(),
                 trial_id=self.trial,mode=self.mode,previous_sha256=self.last)
        digest=sha(canonical(row))
        row['sha256']=digest
        encoded=canonical(row)+b'\n'
        with self.path.open('ab',buffering=0) as stream:
            require(stream.write(encoded)==len(encoded),'JOURNAL_SHORT_WRITE')
            os.fsync(stream.fileno())
        self.count+=1
        self.last=digest

    def validate(self):
        rows=journal_rows(self.path)
        require(len(rows)==self.count and rows and rows[-1]['sha256']==self.last, 'JOURNAL_INCOMPLETE')
        return rows


class Ledger:
    """One ledger per authorized physical edge, irrespective of caller-selected trial ID."""
    def __init__(self, root, trial, mode):
        self.root,self.trial,self.mode=Path(root),trial,mode
        self.lock=None
        self.folder=None

    def __enter__(self):
        ro=self.root
        require(ro.is_dir() and not ro.is_symlink() and ro.resolve()==ro.absolute(),
                'LEDGER_MUST_BE_REAL_EXISTING_DIRECTORY')
        require(ro.stat().st_uid==os.geteuid() and ro.stat().st_mode & 0o077==0,'LEDGER_OWNER_OR_PERMISSIONS')
        self.lock=os.open(str(ro/'OWNER.lock'), os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
        try:
            try:
                fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                raise Blocked('ANOTHER_OWNER')
            for sub in ('by_trial','by_nonce'):
                directory=ro/sub
                if not directory.exists():
                    make_dir(directory)
                require(directory.is_dir() and not directory.is_symlink(),'LEDGER_STRUCTURE')
            try:
                # Taken before any mutable work: a process dying at ANY later boundary cannot restart.
                put(ro/'EDGE_ATTEMPTED.json',dict(trial_id=self.trial,mode=self.mode,automatic_retry=False))
            except FileExistsError:
                raise Blocked('EDGE_ALREADY_ATTEMPTED')
            folder=ro/'by_trial'/self.trial
            make_dir(folder)
            self.folder=folder
            self.journal=Journal(folder,self.trial,self.mode)
            return self
        except BaseException:
            self.__exit__(None,None,None)
            raise

    def __exit__(self, *args):
        if self.lock is not None:
            os.close(self.lock)
            self.lock=None

    def consume(self,ticket,identities,pre_digest,bundle_hash):
        claim=ticket['claims']
        token=sha(canonical(ticket))
        nonce=claim['nonce']
        try:
            put(self.root/'by_nonce'/nonce,dict(trial_id=self.trial,ticket_sha256=token))
        except FileExistsError:
            raise Blocked('NONCE_ALREADY_SPENT')
        # Split after comm in /proc/PID/stat because it may contain whitespace.
        start_ticks=int(Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()[19])
        receipt=dict(trial_id=self.trial,ticket_sha256=token,receipt_nonce=nonce,
                     identities=identities,pre_state_sha256=pre_digest,bundle_hash=bundle_hash,
                     step_count=1,step_size=0.002,reference_index=0,spent=True,mode=self.mode,
                     pid=os.getpid(),process_start_ticks=start_ticks,
                     boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                     consumed_utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),
                     ledger_abspath=str(self.root))
        digest=put(self.folder/'CONSUMED.json',receipt)
        self.journal.append('CONSUMED',receipt_sha256=digest)
        return receipt
