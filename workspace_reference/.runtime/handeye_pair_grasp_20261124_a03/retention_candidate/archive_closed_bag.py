"""Make a no-clobber, readback-verified copy of an explicitly released predecessor."""
import argparse
import bz2
import hashlib
import json
import os
from pathlib import Path
import stat
import sys
import tempfile
import time

from zstd_stream import Zstd


def digest(data):
    return hashlib.sha256(data).hexdigest()


def identity(st):
    return (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns)


def read_closed(station):
    terminal = (station/'terminal.json').read_bytes()
    writer = (station/'archive_writer_summary.json').read_bytes()
    t, w = json.loads(terminal), json.loads(writer)
    if (t.get('status') != 'completed' or type(t.get('commands_published')) is not int
            or t['commands_published'] != 1 or t.get('archive_writer') != w
            or w.get('archive_complete') is not True or w.get('failure') is not None
            or w.get('accepted') != w.get('written') or not w.get('written')
            or any(w.get(k) != 0 for k in ('failed', 'pending', 'inflight', 'rejected'))):
        raise ValueError('station lacks complete one-command evidence: '+str(station))
    return {'station': str(station), 'terminal_sha256': digest(terminal),
            'archive_writer_summary_sha256': digest(writer)}


def chunks(stream, hasher):
    for data in iter(lambda:stream.read(1024*1024), b''):
        hasher.update(data)
        yield data


def bz_transform(source, encode):
    stream = bz2.BZ2Compressor(9) if encode else bz2.BZ2Decompressor()
    for data in source:
        if not encode and stream.eof:
            raise ValueError('data after the single bzip2 stream')
        result = stream.compress(data) if encode else stream.decompress(data)
        if result:
            yield result
    if encode:
        yield stream.flush()
    elif not stream.eof or stream.unused_data:
        raise ValueError('truncated bzip2 stream or trailing data')


def verify(path, codec, original_sha, original_size):
    raw, packed = hashlib.sha256(), hashlib.sha256()
    count = 0
    with path.open('rb') as stream:
        source = chunks(stream, packed)
        restored = bz_transform(source, False) if codec == 'bz2' else Zstd().transform(source)
        for data in restored:
            count += len(data)
            if count > original_size:
                raise ValueError('restored length exceeds original')
            raw.update(data)
    if count != original_size or raw.hexdigest() != original_sha:
        raise ValueError('readback content differs from original')
    return packed.hexdigest(), raw.hexdigest()


def archive(predecessor, successor, codec, released):
    predecessor, successor = Path(predecessor), Path(successor)
    if not released:
        raise ValueError('caller must confirm successor is sealed and predecessor readers have finished')
    if (predecessor != predecessor.resolve() or successor != successor.resolve()
            or predecessor == successor or predecessor.parent != successor.parent):
        raise ValueError('expected distinct canonical sibling station directories')
    old, new = read_closed(predecessor), read_closed(successor)
    source = predecessor/'evidence.bag'
    if codec not in ('zstd3', 'zstd6', 'bz2'):
        raise ValueError('unknown codec')
    name = source.name + {'zstd3': '.l3.zst', 'zstd6': '.l6.zst', 'bz2': '.bz2'}[codec]
    archive_path = predecessor/name
    receipt_path = predecessor/(name+'.verified.json')
    if os.path.lexists(archive_path) or os.path.lexists(receipt_path):
        raise FileExistsError('archive or receipt already exists for '+str(archive_path))
    original = hashlib.sha256()
    sizes = 0
    native = Zstd() if codec.startswith('zstd') else None
    dirfd = os.open(str(predecessor), os.O_RDONLY|os.O_DIRECTORY)
    try:
        with os.fdopen(os.open(str(source), os.O_RDONLY|os.O_NOFOLLOW), 'rb') as inp:
            st = os.fstat(inp.fileno())
            baseline = identity(st)
            if not stat.S_ISREG(st.st_mode) or not st.st_size:
                raise ValueError('source must be a nonempty regular bag')
            if inp.read(13) != b'#ROSBAG V2.0\n':
                raise ValueError('unexpected ROS1 bag header')
            inp.seek(0)
            tic = time.monotonic()
            with tempfile.NamedTemporaryFile(dir=predecessor,prefix='.archive-') as partial:
                it = chunks(inp, original)
                transform = native.transform(it,int(codec[-1])) if native else bz_transform(it,True)
                for data in transform:
                    partial.write(data)
                    sizes += len(data)
                partial.flush()
                os.fsync(partial.fileno())
                compression_sec = time.monotonic()-tic
                tic = time.monotonic()
                archive_sha, restored_sha = verify(Path(partial.name),codec,original.hexdigest(),st.st_size)
                verify_sec = time.monotonic()-tic
                if (identity(os.fstat(inp.fileno()))!=baseline or identity(source.lstat())!=baseline
                        or read_closed(predecessor)!=old or read_closed(successor)!=new):
                    raise ValueError('source or station records changed while archiving')
                if os.fstat(partial.fileno()).st_size!=sizes:
                    raise ValueError('compressed file length changed before publication')
                receipt=dict(schema=1, original=str(source), source_identity=baseline,
                    original_size=st.st_size, original_sha256=original.hexdigest(),
                    archive=str(archive_path), stored_size=sizes, stored_sha256=archive_sha,
                    restored_size=st.st_size, restored_sha256=restored_sha, codec=codec,
                    zstd_library_version=native.version if native else None,
                    predecessor=old, successor=new, caller_attested_no_remaining_predecessor_reader=True,
                    original_retained=True,compression_sec=compression_sec,
                    readback_verification_sec=verify_sec, completed_unix_ns=time.time_ns())
                with tempfile.NamedTemporaryFile(dir=predecessor,prefix='.receipt-') as note:
                    note.write((json.dumps(receipt,indent=2,ensure_ascii=False)+'\n').encode())
                    note.flush()
                    os.fsync(note.fileno())
                    # link() fails on a conflicting final name. The separately
                    # linked verified receipt is the commit marker for readers.
                    os.link(partial.name, archive_path)
                    os.fsync(dirfd)
                    os.link(note.name,receipt_path)
                    os.fsync(dirfd)
                return receipt
    finally:
        os.close(dirfd)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('predecessor',type=Path)
    parser.add_argument('successor',type=Path)
    parser.add_argument('--codec',choices=['zstd3','zstd6','bz2'],default='zstd6')
    parser.add_argument('--predecessor-readers-finished',action='store_true')
    options=parser.parse_args()
    try:
        result=archive(options.predecessor, options.successor, options.codec,
                       options.predecessor_readers_finished)
    except (OSError,ValueError,RuntimeError) as e:
        print(str(e),file=sys.stderr)
        sys.exit(1)
    print(json.dumps(result,ensure_ascii=False))
