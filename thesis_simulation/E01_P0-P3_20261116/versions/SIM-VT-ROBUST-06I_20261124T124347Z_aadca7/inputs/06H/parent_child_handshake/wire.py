"""Linux peer-authenticated packet protocol. Deadline is exclusive on the host's CLOCK_MONOTONIC."""
import ctypes
import json
import os
import select
import signal
import socket
import struct
import time
from persistent_ledger.store import encode, need, sha

NS = 1000000000
STARTUP_NS = 3 * NS
RESPONSE_NS = 350000000
EXIT_NS = NS


def now():
    return time.monotonic_ns()


def exact_expiry(expires, realtime):
    need(type(expires) is int and realtime < expires, 'TICKET_EXPIRED_AT_FINAL')


def before(deadline):
    need(now() < deadline, 'MONOTONIC_DEADLINE')


def read(sock, deadline):
    remaining = (deadline - now()) / NS
    need(remaining > 0 and select.select([sock], [], [], remaining)[0], 'PEER_DEADLINE')
    data, _, flags, _ = sock.recvmsg(131072)
    need(data and not flags & socket.MSG_TRUNC, 'PEER_CLOSED_OR_TRUNCATED')
    before(deadline)
    return data


def send(sock, raw):
    need(sock.send(raw, socket.MSG_DONTWAIT | socket.MSG_NOSIGNAL) == len(raw), 'PACKET_SEND_FAILED')


def peer(sock, expected):
    pid, uid, _ = struct.unpack('3i', sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    need(pid == expected and uid == os.getuid(), 'WRONG_KERNEL_PEER')


def arm_parent(parent):
    libc = ctypes.CDLL(None, use_errno=True)
    need(libc.prctl(1, signal.SIGKILL, 0, 0, 0) == 0 and os.getppid() == parent, 'PARENT_GONE')


def grant_request(prep):
    return ('FINAL1 %s %s %d %d' % (sha(encode(prep)), prep['ticket_sha256'], prep['child_pid'], prep['parent_pid'])).encode('ascii')


def grant(prep, ack):
    return ('GRANT1 %s %s %d %d %d %d %d' % (sha(encode(prep)), prep['ticket_sha256'], prep['child_pid'],
                prep['parent_pid'], ack['parent_ack_ns'], prep['deadline_mono_ns'], prep['expires_at_ns'])).encode('ascii')


def recv_json(sock, deadline):
    wire = read(sock, deadline)
    body = json.loads(wire)
    need(encode(body) == wire, 'NONCANONICAL_PACKET')
    return body
