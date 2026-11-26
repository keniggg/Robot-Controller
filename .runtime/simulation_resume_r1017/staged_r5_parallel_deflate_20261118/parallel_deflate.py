"""Offline R5 compressor candidate producing one standard zlib stream."""
from concurrent.futures import ThreadPoolExecutor
import struct
import threading
import time
import zlib

WORKERS = 4
FRAME_BYTES = 653 * 489 * 7
HISTORY_BYTES = 1 << zlib.MAX_WBITS


def _compress_slice(source, begin, end, final):
    started = time.thread_time_ns()
    previous = source[max(0, begin - HISTORY_BYTES):begin]
    options = dict(level=1, wbits=-zlib.MAX_WBITS)
    if previous:
        options['zdict'] = previous
    compressor = zlib.compressobj(**options)
    mode = zlib.Z_FINISH if final else zlib.Z_SYNC_FLUSH
    fragment = compressor.compress(source[begin:end]) + compressor.flush(mode)
    return fragment, time.thread_time_ns() - started


class ParallelDeflate:
    """One owner, four reusable workers, one bounded frame in flight."""

    def __init__(self):
        self.owner = threading.get_ident()
        self.pool = ThreadPoolExecutor(max_workers=WORKERS, thread_name_prefix='r5-deflate')
        self.worker_ids = ()
        self.last_worker_cpu_ns = None

    def __enter__(self):
        # Verify true worker concurrency and exclude worker creation from the
        # comparison. Benchmark frame 0 is still reported separately.
        barrier = threading.Barrier(WORKERS)

        def started():
            identity = threading.get_ident()
            barrier.wait(timeout=5.)
            return identity

        try:
            pending = [self.pool.submit(started) for _ in range(WORKERS)]
            self.worker_ids = tuple(sorted(future.result(timeout=6.) for future in pending))
            if len(set(self.worker_ids)) != WORKERS:
                raise RuntimeError('parallel deflate requires four distinct workers')
        except BaseException:
            self.pool.shutdown(wait=True)
            raise
        return self

    def __exit__(self, *exc):
        self.pool.shutdown(wait=True)

    def compress(self, transformed):
        if (threading.get_ident() != self.owner or len(self.worker_ids) != WORKERS
                or type(transformed) is not bytes or len(transformed) != FRAME_BYTES):
            raise ValueError('owner and exact transformed RGB-D frame required')
        self.last_worker_cpu_ns = None
        view = memoryview(transformed)
        bounds = [index * FRAME_BYTES // WORKERS for index in range(WORKERS + 1)]
        pending = [self.pool.submit(_compress_slice, view, begin, end, index == WORKERS - 1)
                   for index, (begin, end) in enumerate(zip(bounds, bounds[1:]))]
        checksum = struct.pack('!I', zlib.adler32(transformed))
        fragments, worker_cpu_ns = zip(*(future.result() for future in pending))
        self.last_worker_cpu_ns = sum(worker_cpu_ns)
        # 0x7801: DEFLATE, 32 KiB window, no external dictionary, fastest
        # level and valid FCHECK. Each of the first three raw streams ends at a
        # byte-aligned nonfinal block. Prior output supplies the next slice's
        # compressor history. Only the fourth slice emits a final block.
        return b'\x78\x01' + b''.join(fragments) + checksum
