"""Single-owner anonymous-pipe framing with bounded synchronous I/O.

Identical node_pipe bytes. No writer/reader queue or background transport
threads. A call returns only after its actual bytes have been written/read.
"""
import json
import math
import os
import select
import struct
import threading
import time

from .node_pipe import MAX_HEADER, MAX_PAYLOAD


def _wait(fd, event, deadline):
    poller = select.poll()
    poller.register(fd, event)
    while True:
        left = deadline - time.monotonic()
        if left <= 0:
            raise TimeoutError('direct graph pipe real wall deadline')
        if poller.poll(max(1, math.ceil(left * 1000.))):
            return


def _read(fd, size, deadline):
    chunks = []
    left = size
    while left:
        if time.monotonic() >= deadline:
            raise TimeoutError('direct graph pipe real wall deadline')
        try:
            value = os.read(fd, left)
        except BlockingIOError:
            _wait(fd, select.POLLIN, deadline)
            continue
        if not value:
            raise EOFError('node pipe closed during frame')
        chunks.append(value)
        left -= len(value)
    return b''.join(chunks)


def receive(fd, deadline):
    size = struct.unpack('!I', _read(fd, 4, deadline))[0]
    if not 0 < size <= MAX_HEADER:
        raise ValueError('invalid node pipe header size')
    header = json.loads(_read(fd, size, deadline))
    size = header.get('payload_size')
    if type(size) is not int or not 0 <= size <= MAX_PAYLOAD:
        raise ValueError('invalid node pipe payload size')
    return header, _read(fd, size, deadline)


class DirectWriter:
    def __init__(self, stream):
        self.fd = stream.fileno()
        os.set_blocking(self.fd, False)
        self.owner = threading.get_ident()
        self.count = self.sent = 0
        self.failure = None

    def send(self, header, payload=b'', *, deadline=None):
        if threading.get_ident() != self.owner:
            raise RuntimeError('direct graph pipe has one synchronous owner')
        if self.failure:
            raise RuntimeError(self.failure)
        if not isinstance(payload, bytes) or len(payload) > MAX_PAYLOAD:
            raise ValueError('invalid node pipe payload')
        header = dict(header, payload_size=len(payload), wire_sequence=self.count + 1)
        raw = json.dumps(header, allow_nan=False, separators=(',', ':')).encode()
        if not 0 < len(raw) <= MAX_HEADER:
            raise ValueError('invalid node pipe header')
        deadline = time.monotonic() + 3. if deadline is None else deadline
        self.count += 1
        try:
            for part in (struct.pack('!I', len(raw)) + raw, payload):
                view = memoryview(part)
                while view:
                    if time.monotonic() >= deadline:
                        raise TimeoutError('direct graph pipe real wall deadline')
                    try:
                        size = os.write(self.fd, view)
                    except BlockingIOError:
                        _wait(self.fd, select.POLLOUT, deadline)
                        continue
                    if not size:
                        raise BrokenPipeError('node pipe made no write progress')
                    view = view[size:]
            self.sent += 1
        except BaseException as exc:
            self.failure = repr(exc)
            raise

    def metrics(self):
        return dict(enqueued=self.count, sent=self.sent, pending_bytes=0,
                    maximum_pending_bytes=0, maximum_queue_wait_sec=0.,
                    failure=self.failure, direct_synchronous=True,
                    background_transport_threads=0)

    def close(self):
        # Streams remain owned and closed by the graph process owner.
        return None
