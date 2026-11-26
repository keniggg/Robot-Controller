"""Candidate only: single-owner bounded read-ahead, unchanged frame format.

No deadline renewal or asynchronous I/O. Failure latching remains the caller's
responsibility. As in the existing reader, zero payload has no post-JSON final
deadline check. Every nonempty read checks the absolute deadline even when all
bytes were prefetched. Retained read-ahead is at most 64 KiB; returned payloads
retain the original protocol's independently enforced size limit.
"""
import json
import os
import struct
import threading
import time

from simulation_validation.direct_graph_pipe import _wait
from simulation_validation.node_pipe import MAX_HEADER, MAX_PAYLOAD
import select


class BufferedResponseReader:
    LIMIT = 65536

    def __init__(self, fd):
        self.fd = fd
        self.owner = threading.get_ident()
        self.buffer = b''
        self.offset = 0
        self.successful_read_calls = 0
        self.max_retained = 0

    @property
    def retained_bytes(self):
        return len(self.buffer) - self.offset

    def _read(self, size, deadline):
        chunks = []
        remaining = size
        while remaining:
            if time.monotonic() >= deadline:
                raise TimeoutError('direct graph pipe real wall deadline')
            if not self.retained_bytes:
                try:
                    value = os.read(self.fd, self.LIMIT)
                    self.successful_read_calls += 1
                except BlockingIOError:
                    _wait(self.fd, select.POLLIN, deadline)
                    continue
                if not value:
                    raise EOFError('node pipe closed during frame')
                self.buffer, self.offset = value, 0
                self.max_retained = max(self.max_retained, len(value))
            count = min(remaining, self.retained_bytes)
            chunks.append(self.buffer[self.offset:self.offset + count])
            self.offset += count
            remaining -= count
            if not self.retained_bytes:
                self.buffer, self.offset = b'', 0
        return b''.join(chunks)

    def receive(self, deadline):
        if threading.get_ident() != self.owner:
            raise RuntimeError('buffered graph response reader has one owner')
        size = struct.unpack('!I', self._read(4, deadline))[0]
        if not 0 < size <= MAX_HEADER:
            raise ValueError('invalid node pipe header size')
        header = json.loads(self._read(size, deadline))
        size = header.get('payload_size')
        if type(size) is not int or not 0 <= size <= MAX_PAYLOAD:
            raise ValueError('invalid node pipe payload size')
        return header, self._read(size, deadline)
