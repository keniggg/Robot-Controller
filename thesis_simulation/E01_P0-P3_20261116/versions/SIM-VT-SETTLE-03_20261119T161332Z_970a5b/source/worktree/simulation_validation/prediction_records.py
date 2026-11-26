"""Lossless full-step records on the experiment disk, with bounded buffering.

Compression changes storage only. Every original JSON line is retained;
readers also accept older uncompressed evidence. No secondary disk or queue.
"""
import gzip
import importlib.util
import queue
import threading
import time
from functools import lru_cache
from pathlib import Path

CODEC_PATH=Path(__file__).parent/'_vendor/ujson_5_10_0/ujson.cpython-38-x86_64-linux-gnu.so'
CODEC_SHA256='328c893f2e82f70fbb0ba283b4b9143180bc2188f09c67ffb42d908cc80fcdc6'


class BufferedTraceWriter:
    """Bounded lossless compression outside the physics thread.

    Strict JSON encoding still happens before the next physical step. At most
    eight 64-KiB chunks queue on the same verified disk; backpressure and any
    writer error stop the caller. Close joins, flushes and reports errors before
    a result can be hashed or accepted. No sample dropping or delayed checks.
    """
    chunk_size = 64 * 1024

    def __init__(self, path):
        self.stream = gzip.GzipFile(filename=str(path), mode='xb', compresslevel=1, mtime=0)
        self.queue = queue.Queue(maxsize=8)
        self.buffer = []
        self.buffer_size = 0
        self.closed = False
        self.failure = None
        self.records = self.bytes = self.chunks = 0
        self.wait_ns = self.write_ns = self.write_cpu_ns = self.close_ns = 0
        self.maximum_queued_chunks = 0
        self.thread = threading.Thread(target=self._run, name='prediction-lossless-trace-writer', daemon=True)
        self.thread.start()

    def _check(self):
        if self.failure is not None:
            raise OSError('PREDICTION_TRACE_WRITER_FAILED: '+self.failure)

    def _enqueue(self, data, event=None):
        self._check()
        began = time.perf_counter_ns()
        try:
            self.queue.put((data, event), timeout=1.)
        except queue.Full as exc:
            raise OSError('PREDICTION_TRACE_BACKPRESSURE_TIMEOUT') from exc
        finally:
            self.wait_ns += time.perf_counter_ns()-began
        self.maximum_queued_chunks = max(self.maximum_queued_chunks, self.queue.qsize())
        self._check()

    def _send_buffer(self):
        if self.buffer:
            self._enqueue(b''.join(self.buffer))
            self.buffer.clear()
            self.buffer_size = 0

    def write(self, value):
        if self.closed:
            raise ValueError('trace writer already closed')
        self._check()
        raw = value.encode('utf-8')
        self.records += 1
        self.bytes += len(raw)
        offset=0
        while offset<len(raw):
            count=min(len(raw)-offset,self.chunk_size-self.buffer_size)
            self.buffer.append(raw[offset:offset+count])
            self.buffer_size+=count
            offset+=count
            if self.buffer_size==self.chunk_size:self._send_buffer()
        return len(value)

    def flush(self):
        if self.closed:
            raise ValueError('trace writer already closed')
        self._send_buffer()
        ready = threading.Event()
        self._enqueue(b'', ready)
        if not ready.wait(5.):
            self._check()
            raise OSError('PREDICTION_TRACE_FLUSH_TIMEOUT')
        self._check()

    def _run(self):
        try:
            while True:
                raw, ready = self.queue.get()
                if raw is None:
                    break
                began, cpu = time.perf_counter_ns(), time.thread_time_ns()
                if raw:
                    self.stream.write(raw)
                    self.chunks += 1
                else:
                    self.stream.flush()
                self.write_ns += time.perf_counter_ns()-began
                self.write_cpu_ns += time.thread_time_ns()-cpu
                if ready is not None:
                    ready.set()
        except BaseException as exc:
            self.failure = repr(exc)
        finally:
            try:
                self.stream.close()
            except BaseException as exc:
                self.failure = self.failure or repr(exc)

    def close(self):
        if self.closed:
            self._check()
            return
        began = time.perf_counter_ns()
        try:
            self._send_buffer()
            self._enqueue(None)
            self.thread.join(10.)
            if self.thread.is_alive():
                raise OSError('PREDICTION_TRACE_WRITER_SHUTDOWN_TIMEOUT')
            self._check()
        finally:
            self.closed = True
            self.close_ns += time.perf_counter_ns()-began

    def metrics(self):
        complete=self.closed and not self.thread.is_alive() and self.failure is None
        return dict(records=self.records, uncompressed_bytes=self.bytes, chunks_written=self.chunks,
            maximum_queued_chunks=self.maximum_queued_chunks, queue_capacity_chunks=8,
            enqueue_and_backpressure_wall_sec=self.wait_ns/1e9,
            background_compression_io_wall_sec=self.write_ns/1e9,
            background_compression_io_thread_cpu_sec=self.write_cpu_ns/1e9,
            close_wait_wall_sec=self.close_ns/1e9, failure=self.failure,
            fully_closed=complete, background_times_overlap_foreground=True,
            dropped_records=0 if complete else None)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


@lru_cache(maxsize=1)
def trace_encoder():
    """Load only the byte-verified, private encoder; never use a global install."""
    import os
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('private native trace encoder requires kernel isolation')
    from .evidence import checked_path
    path=checked_path(dict(path=str(CODEC_PATH),sha256=CODEC_SHA256))
    spec=importlib.util.spec_from_file_location('simulation_validation._trace_codec.ujson',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    if module.__version__!='5.10.0':raise ValueError('trace codec version changed')
    return module


def encode_trace_record(value):
    # Strict finite-number encoding remains inline before the next mj_step.
    # Standard-library json still decodes all evidence used by validators.
    try:
        return trace_encoder().dumps(value,ensure_ascii=True,allow_nan=False,
                                     escape_forward_slashes=False)+'\n'
    except OverflowError as exc:
        raise ValueError('trace record cannot be encoded as strict finite JSON') from exc


def open_prediction_trace(path, mode):
    path=Path(path)
    if mode not in ('xt','rt'):
        raise ValueError('exclusive trace creation or read-only access required')
    if path.suffix!='.gz':
        return path.open(mode,encoding='utf-8',buffering=1024*1024)
    if mode=='rt':
        return gzip.open(path,'rt',encoding='utf-8')
    # GzipFile does not own a supplied file object. Use the ordinary path
    # constructor so close() also flushes/closes the physical SSD descriptor.
    return BufferedTraceWriter(path)
