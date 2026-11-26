"""Constructed pipe peers exercise lifecycle boundaries, not MoveIt/physics."""
import io
import json
import selectors
import subprocess
import sys
import threading

import pytest

from simulation_validation.native_moveit import NativeMoveIt
from simulation_validation.transport import UnavailableBoundary


@pytest.fixture
def peer(tmp_path):
    instances=[]
    def create(code):
        native=NativeMoveIt.__new__(NativeMoveIt)
        native.output=tmp_path;native.sequence=0;native.closed=False;native.buffer=b''
        native.lock=threading.RLock();native.stop_requested=threading.Event();native.terminal_failure=None
        native.stdout=io.BytesIO();native.log=io.StringIO()
        native.process=subprocess.Popen([sys.executable,'-c',code],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
        native.selector=selectors.DefaultSelector()
        native.selector.register(native.process.stdout,selectors.EVENT_READ)
        instances.append(native);return native
    yield create
    for native in instances:
        if native.process.poll() is None:native.process.kill()
        native.process.wait(timeout=1.)
        native.selector.close();native.process.stdin.close();native.process.stdout.close()


def test_startup_time_separate_from_unchanged_query_deadline(peer):
    ready=dict(schema=1,phase='model_ready',hardware_connected=False,ros_connections=0,
        neutral_fcl=dict(schema=1,valid=False,hardware_connected=False,ros_connections=0))
    native=peer('import sys,time\ntime.sleep(.2)\nprint('+repr('SIM_READY '+json.dumps(ready))+',flush=True)\n'
        'sys.stdin.readline()\ntime.sleep(.2)\nprint(\'SIM_RESULT {"valid": true}\',flush=True)')
    native.await_model_ready(timeout=2.)
    assert native.sequence==0 and native.terminal_failure is None
    receipt=json.loads((native.output/'startup_readiness.json').read_bytes())
    assert receipt['status']=='MODEL_READY' and receipt['original_pipe_timeout_sec']==8.
    assert receipt['response']['neutral_fcl']['valid'] is False  # readiness grants no motion
    with pytest.raises(TimeoutError,match='planning response deadline'):
        native.query({'operation':'constructed_slow_query'},timeout=.05)
    assert native.sequence==1 and native.terminal_failure['operation']=='constructed_slow_query'


@pytest.mark.parametrize('code,message',[
    ('import time;time.sleep(10)','initialization deadline'),
    ('raise SystemExit(2)','initialization'),
    ('print(\'SIM_READY {"schema": 1}\',flush=True)','readiness response invalid'),
    ('print(\'SIM_RESULT {"valid": true}\',flush=True)','before readiness'),
])
def test_bad_or_absent_ready_is_terminal_without_request_or_retry(peer,code,message):
    native=peer(code)
    with pytest.raises((TimeoutError,RuntimeError),match=message):native.await_model_ready(timeout=.2)
    assert native.sequence==0 and native.terminal_failure['operation']=='model_initialization'
    with pytest.raises(UnavailableBoundary):native.query({'operation':'must_not_send'})
    receipt=json.loads((native.output/'startup_readiness.json').read_bytes())
    assert receipt['status']=='MODEL_STARTUP_FAILED' and 'error' in receipt
