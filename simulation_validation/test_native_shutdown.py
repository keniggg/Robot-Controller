"""Pipe cancellation regression with a constructed peer, not MoveIt/physics."""
import io
import selectors
import subprocess
import sys
import threading
import time

import pytest

from simulation_validation.native_moveit import NativeMoveIt
from simulation_validation.transport import SimulationShutdown
from simulation_validation.transport import UnavailableBoundary


def test_stop_interrupts_inflight_pipe_query_and_keeps_its_error_receipt():
    native=NativeMoveIt.__new__(NativeMoveIt)
    native.lock=threading.RLock();native.stop_requested=threading.Event()
    native.sequence=0;native.closed=False;native.buffer=b''
    native.stdout=io.BytesIO();native.log=io.StringIO()
    native.process=subprocess.Popen([sys.executable,'-c',
        'import sys,time; sys.stdin.readline(); time.sleep(10)'],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
    native.selector=selectors.DefaultSelector()
    native.selector.register(native.process.stdout,selectors.EVENT_READ)
    caught=[]
    def query():
        try:native.query({'operation':'constructed_peer'},timeout=8.)
        except BaseException as exc:caught.append(exc)
    worker=threading.Thread(target=query,daemon=True);worker.start()
    try:
        deadline=time.monotonic()+1.
        while not native.sequence and time.monotonic()<deadline:time.sleep(.001)
        assert native.sequence==1
        started=time.monotonic();native.request_stop();worker.join(.5)
        assert not worker.is_alive() and time.monotonic()-started<.5
        assert len(caught)==1 and isinstance(caught[0],SimulationShutdown)
        assert 'SimulationShutdown' in native.log.getvalue()
        with pytest.raises(SimulationShutdown):native.query({'operation':'late'})
        assert native.sequence==1
    finally:
        native.request_stop();native.process.kill();native.process.wait(timeout=1.)
        worker.join(1.);native.selector.close()
        native.process.stdin.close();native.process.stdout.close()


def test_pipe_deadline_preserves_first_failure_and_refuses_more_queries():
    native=NativeMoveIt.__new__(NativeMoveIt)
    native.lock=threading.RLock();native.stop_requested=threading.Event()
    native.sequence=0;native.closed=False;native.buffer=b'';native.terminal_failure=None
    native.stdout=io.BytesIO();native.log=io.StringIO()
    native.process=subprocess.Popen([sys.executable,'-c',
        'import sys,time; sys.stdin.readline(); time.sleep(10)'],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
    native.selector=selectors.DefaultSelector();native.selector.register(native.process.stdout,selectors.EVENT_READ)
    try:
        with pytest.raises(TimeoutError):native.query({'operation':'constructed_stalled_peer'},timeout=.1)
        assert native.terminal_failure['sequence']==1
        with pytest.raises(UnavailableBoundary,match='NATIVE_PLANNING_TRANSPORT_FAILED'):
            native.query({'operation':'must_not_send'})
        assert native.sequence==1
        assert 'native planning response deadline' in native.log.getvalue()
        assert 'process_before' in native.log.getvalue() and 'process_after' in native.log.getvalue()
    finally:
        native.process.kill();native.process.wait(timeout=1.)
        native.selector.close();native.process.stdin.close();native.process.stdout.close()
