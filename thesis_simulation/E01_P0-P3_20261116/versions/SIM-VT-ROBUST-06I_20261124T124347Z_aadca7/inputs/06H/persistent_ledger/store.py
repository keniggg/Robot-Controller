"""Append-only local burn marks. An independently administered witness must survive restoration of this filesystem."""
import fcntl
import hashlib
import json
import os
import re
from pathlib import Path
from contextlib import contextmanager


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=True, allow_nan=False).encode('ascii')


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def sync_dir(directory):
    fd = os.open(str(directory), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def append_once(path, value):
    try:
        fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    except FileExistsError:
        raise ValueError('ALREADY_CONSUMED:' + path.parent.name)
    # Even a partial write has burned this identifier.
    with os.fdopen(fd, 'wb') as stream:
        stream.write(encode(value))
        stream.flush()
        os.fsync(stream.fileno())
    sync_dir(path.parent)


@contextmanager
def writer(root):
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    where = root / 'writer.lock'
    with where.open('a+b') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('CONCURRENT_WRITER')
        yield


def claim(root, trial, nonce, digest):
    need(re.fullmatch(r'[a-zA-Z0-9_-]{1,96}', trial) and re.fullmatch('[0-9a-f]{32}', nonce)
         and re.fullmatch('[0-9a-f]{64}', digest), 'CLAIM_IDENTIFIER')
    indices = [('by_trial', trial), ('by_nonce', nonce), ('by_ticket', digest)]
    for key, value in indices:
        dest = root / key
        dest.mkdir(exist_ok=True, mode=0o700)
        if (dest / value).exists():
            raise ValueError('ALREADY_CONSUMED:' + key)
    row = root / 'by_trial' / trial
    row.mkdir(mode=0o700)
    sync_dir(row.parent)
    record = dict(trial_id=trial, nonce=nonce, ticket_sha256=digest)
    append_once(row / 'ATTEMPT.json', record)
    for key, value in indices[1:]:
        append_once(root / key / value, record)
    sync_dir(root)
    return row
