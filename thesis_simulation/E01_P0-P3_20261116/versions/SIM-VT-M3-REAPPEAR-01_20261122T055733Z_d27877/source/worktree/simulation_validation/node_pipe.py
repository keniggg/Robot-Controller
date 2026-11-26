"""Finite, ordered anonymous-pipe transport; JSON headers and raw ROS bytes.

No socket, pickle, timestamp refresh, dropped samples or remote command API.
Only a trusted local parent and its kernel-isolated child own these pipes.
"""
import json
import queue
import struct
import threading
import time

MAX_HEADER = 1 << 20
MAX_PAYLOAD = 16 << 20


def read_exact(stream, size):
    chunks = []
    remaining = size
    while remaining:
        chunk = stream.read(remaining)
        if not chunk:
            raise EOFError('node pipe closed during frame')
        chunks.append(chunk)
        remaining -= len(chunk)
    return b''.join(chunks)


def read_frame(stream):
    size = struct.unpack('!I', read_exact(stream, 4))[0]
    if not 0 < size <= MAX_HEADER:
        raise ValueError('invalid node pipe header size')
    header = json.loads(read_exact(stream, size))
    payload_size = header.get('payload_size')
    if type(payload_size) is not int or not 0 <= payload_size <= MAX_PAYLOAD:
        raise ValueError('invalid node pipe payload size')
    return header, read_exact(stream, payload_size)


def write_all(stream, payload):
    view=memoryview(payload)
    while view:
        written=stream.write(view)
        if not written:raise BrokenPipeError('node pipe made no write progress')
        view=view[written:]


class OrderedWriter:
    def __init__(self, stream, *, max_pending=256, max_bytes=64 << 20):
        self.stream = stream
        self.queue = queue.Queue(maxsize=max_pending)
        self.max_bytes = max_bytes
        self.pending_bytes = 0
        self.maximum_pending_bytes = 0
        self.maximum_queue_wait_ns = 0
        self.count = 0
        self.sent = 0
        self.failure = None
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, name='isolated-node-pipe-writer', daemon=True)
        self.thread.start()

    def send(self, header, payload=b''):
        if not isinstance(payload, bytes) or len(payload) > MAX_PAYLOAD:
            raise ValueError('invalid node pipe payload')
        with self.lock:
            if self.failure:
                raise RuntimeError(self.failure)
            header = dict(header, payload_size=len(payload), wire_sequence=self.count+1)
            raw = json.dumps(header, allow_nan=False, separators=(',', ':')).encode()
            if not 0 < len(raw) <= MAX_HEADER:
                raise ValueError('invalid node pipe header')
            size = len(raw)+len(payload)+4
            if self.pending_bytes+size > self.max_bytes:
                raise RuntimeError('NODE_PIPE_BYTE_BUDGET')
            self.queue.put_nowait((struct.pack('!I', len(raw))+raw, payload, size, time.monotonic_ns()))
            self.pending_bytes += size
            self.maximum_pending_bytes = max(self.maximum_pending_bytes, self.pending_bytes)
            self.count += 1

    def _run(self):
        try:
            while True:
                entry = self.queue.get()
                if entry is None:
                    return
                header, payload, size, entered = entry
                self.maximum_queue_wait_ns = max(self.maximum_queue_wait_ns, time.monotonic_ns()-entered)
                write_all(self.stream,header)
                write_all(self.stream,payload)
                self.stream.flush()
                with self.lock:
                    self.pending_bytes -= size
                    self.sent += 1
        except BaseException as exc:
            self.failure = repr(exc)

    def metrics(self):
        return dict(enqueued=self.count, sent=self.sent, pending_bytes=self.pending_bytes,
                    maximum_pending_bytes=self.maximum_pending_bytes,
                    maximum_queue_wait_sec=self.maximum_queue_wait_ns/1e9, failure=self.failure)

    def close(self, timeout=2.):
        self.queue.put(None, timeout=timeout)
        self.thread.join(timeout)
        if self.thread.is_alive():
            raise RuntimeError('NODE_PIPE_WRITER_SHUTDOWN_TIMEOUT')


def message_class(description):
    from roslib.message import get_message_class
    cls = get_message_class(description['type'])
    if cls is None or cls._md5sum != description['md5sum']:
        raise ValueError('node pipe ROS message type/MD5 mismatch')
    return cls


def description(cls):
    return dict(type=cls._type, md5sum=cls._md5sum)
