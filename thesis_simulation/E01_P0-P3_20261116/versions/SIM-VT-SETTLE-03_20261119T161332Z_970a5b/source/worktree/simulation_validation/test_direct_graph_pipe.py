"""Actual anonymous-pipe contracts; no physical or completion evidence."""
import io
import json
import os
import queue
import struct
import threading
import time
from types import SimpleNamespace

import pytest

from simulation_validation.direct_graph_pipe import DirectWriter, receive
from simulation_validation.node_pipe import OrderedWriter, read_frame, MAX_HEADER
from simulation_validation.graph_process import GraphProcess


def pipes():
    read, write = os.pipe()
    os.set_blocking(read, False)
    return os.fdopen(read, 'rb', buffering=0), os.fdopen(write, 'wb', buffering=0)


def test_real_pipe_large_bytes_and_integer_stamp_match_legacy_framing():
    reader, writer = pipes()
    received = []
    raw = bytes(range(256)) * 8192
    header = dict(operation='update', source_stamp_ns=1794360527127113481)
    thread = threading.Thread(target=lambda: received.append(receive(reader.fileno(), time.monotonic()+2)))
    thread.start()
    try:
        direct = DirectWriter(writer)
        direct.send(header, raw)
        thread.join(2)
        assert not thread.is_alive()
        legacy = io.BytesIO(); old = OrderedWriter(legacy)
        old.send(header, raw); old.close()
        assert received == [read_frame(io.BytesIO(legacy.getvalue()))]
        assert direct.metrics()['sent'] == 1
        assert direct.metrics()['pending_bytes'] == 0
    finally:
        writer.close(); reader.close()


def test_read_deadline_uses_real_wall_time_when_no_message_arrives():
    reader, writer = pipes()
    try:
        start = time.monotonic()
        with pytest.raises(TimeoutError):receive(reader.fileno(), start+.04)
        assert .035 <= time.monotonic()-start < .5
    finally:
        writer.close(); reader.close()


def test_backpressure_write_is_bounded_and_latches_failure():
    reader, writer = pipes()
    try:
        direct = DirectWriter(writer); start = time.monotonic()
        with pytest.raises(TimeoutError):direct.send(dict(operation='update'), b'x'*(2<<20), deadline=start+.04)
        assert time.monotonic()-start < .5
        assert direct.count == 1 and direct.sent == 0
        with pytest.raises(RuntimeError):direct.send(dict(operation='next_command'))
        assert direct.count == 1
    finally:
        writer.close(); reader.close()


@pytest.mark.parametrize('raw,error', [(b'\0\0',EOFError), (struct.pack('!I',MAX_HEADER+1),ValueError),
    (struct.pack('!I',18)+b'{"payload_size":-1}',ValueError)])
def test_truncated_or_invalid_frame_has_no_fabricated_response(raw,error):
    reader, writer = pipes()
    try:
        writer.write(raw);writer.close()
        with pytest.raises(error):receive(reader.fileno(),time.monotonic()+1)
    finally:
        writer.close();reader.close()


def test_second_thread_cannot_become_an_unordered_writer():
    reader, writer = pipes();errors=[]
    direct = DirectWriter(writer)
    def other():
        try:direct.send(dict(operation='commit_written'))
        except Exception as e:errors.append(e)
    t=threading.Thread(target=other);t.start();t.join()
    try:
        assert len(errors)==1 and 'one synchronous owner' in str(errors[0])
        assert direct.count==0
    finally:
        writer.close();reader.close()


@pytest.mark.parametrize('bad', ['operation','sequence','payload','eof','timeout'])
def test_direct_graph_call_rejects_wrong_or_late_ack_before_next_command(tmp_path,bad):
    request_read,request_write=pipes();response_read,response_write=pipes()
    graph=GraphProcess.__new__(GraphProcess)
    graph.direct_pipe=True;graph.failure=None;graph.counter=graph.received=0
    graph.snapshot={};graph.costs={};graph.output=tmp_path
    graph.writer=DirectWriter(request_write)
    graph.process=SimpleNamespace(stdout=response_read)
    def peer():
        try:
            row,raw=receive(request_read.fileno(),time.monotonic()+1)
            if bad=='eof':return
            if bad=='timeout':time.sleep(.1);return
            response=dict(operation='status' if bad=='operation' else row['operation'],index=row['index'])
            writer=DirectWriter(response_write)
            if bad=='sequence':writer.count=1
            writer.send(response,b'x' if bad=='payload' else b'')
        finally:response_write.close()
    t=threading.Thread(target=peer);t.start()
    try:
        with pytest.raises((ValueError,EOFError,TimeoutError)):
            graph._call('commit_written',dict(actual_targets=[0.]*8),timeout=.04 if bad=='timeout' else 1.)
        assert graph.failure is not None
        counter=graph.counter
        with pytest.raises(RuntimeError):graph._call('next_command')
        assert graph.counter==counter
    finally:
        t.join(2);request_read.close();request_write.close();response_read.close();response_write.close()
