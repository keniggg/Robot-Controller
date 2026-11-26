"""Constructed clock/IPC faults only; no physical prediction success claims."""
from copy import deepcopy
import json
import fcntl
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest

from .async_transport import AsyncTransport
from .evidence import reference, write_new
from .prediction_clock import Publisher, Reader, validate_receipt, FIELDS, HEADER_BYTES


@pytest.fixture
def bus(tmp_path):
    epoch=1_794_411_764_428_249_199
    b=AsyncTransport({},epoch,task_clock_binding=dict(source_epoch_ns=epoch,
        monotonic_origin_ns=20_000_000_000),task_clock_output=tmp_path/'clock').install()
    try:yield b
    finally:b.close()


def publisher(tmp_path,bus,timeout=.04,resource=3.,**kw):
    return Publisher(tmp_path/'budget',bus.task_clock,timeout,
        time.monotonic_ns()+round(resource*1e9),dict(plan_id='test',snapshot_stamp_sec=1.25),**kw)


def test_real_wait_and_detached_reader_do_not_advance_physical_budget(tmp_path,bus):
    p=publisher(tmp_path,bus);start=bus.now_ns
    try:
        # A real second process receives the typed clock, but has no stepping owner.
        code=('import json,sys,time;from simulation_validation.prediction_clock import Reader;'
              'r=Reader(json.loads(sys.argv[1]));a=r.sample()["source_ns"];time.sleep(.06);'
              'print(json.dumps(dict(before=a,after=r.sample()["source_ns"],expired=r.expired())))')
        result=subprocess.run([sys.executable,'-B','-s','-c',code,json.dumps(p.ref)],
                              check=True,capture_output=True,text=True,timeout=3.)
        row=json.loads(result.stdout)
        assert row==dict(before=start,after=start,expired=False) and bus.now_ns==start
        r=Reader(p.ref)
        bus.advance(start+39_998_000);p.publish();assert not r.expired()
        bus.advance(start+40_000_000);p.publish();assert r.expired()
        with pytest.raises(ValueError,match='physical application'):
            validate_receipt(r.receipt(),plan_id='test',timeout_sec=.04,wall_sec=0.)
    finally:p.close()


def test_host_resource_watchdog_expires_even_when_world_clock_stops(tmp_path,bus):
    p=publisher(tmp_path,bus,timeout=40.,resource=.04)
    try:
        r=Reader(p.ref);time.sleep(.06);p.publish();assert r.expired()
        assert bus.now_ns==p.contract['source_start_ns']
        with pytest.raises(ValueError,match='resource watchdog'):
            validate_receipt(r.receipt(),plan_id='test',timeout_sec=40.,wall_sec=.04)
    finally:p.close()


def test_absolute_source_deadline_includes_transmission_and_cannot_be_renewed(tmp_path,bus):
    deadline=bus.now_ns+40_000_000
    bus.advance(bus.now_ns+10_000_000)
    p=publisher(tmp_path,bus,source_deadline_ns=deadline)
    try:
        assert p.contract['source_deadline_ns']==deadline and p.contract['timeout_sec']==.03
    finally:p.close()
    with pytest.raises(ValueError,match='cannot renew'):
        Publisher(tmp_path/'renewal',bus.task_clock,.04,time.monotonic_ns()+1_000_000_000,
                  dict(plan_id='test'),source_deadline_ns=bus.now_ns+41_000_000)


@pytest.mark.parametrize('fault',['owner','source_regression','sequence_regression','heartbeat_stale',
                                  'heartbeat_future','producer_regression'])
def test_invalid_or_stale_clock_fails_closed(tmp_path,bus,fault):
    p=publisher(tmp_path,bus)
    try:
        bus.advance(bus.now_ns+2_000_000);p.publish();r=Reader(p.ref)
        f=p.output/'current.json';row=json.loads(f.read_text())
        if fault=='owner':row['contract_sha256']='0'*64
        elif fault=='source_regression':row['source_ns']-=1
        elif fault=='sequence_regression':row['sequence']-=1
        elif fault=='heartbeat_stale':row['producer_monotonic_ns']-=2_000_000_000
        elif fault=='heartbeat_future':row['producer_monotonic_ns']+=2_000_000_000
        elif fault=='producer_regression':row['producer_monotonic_ns']-=1
        f.write_text(json.dumps(row))
        fcntl.flock(p.fd,fcntl.LOCK_EX)
        try:
            p.mapping[:HEADER_BYTES]=bytes.fromhex(row['contract_sha256'])
            p.mapping[HEADER_BYTES:]=FIELDS.pack(row['sequence'],row['source_ns'],row['producer_monotonic_ns'])
        finally:fcntl.flock(p.fd,fcntl.LOCK_UN)
        with pytest.raises(ValueError):r.expired()
    finally:p.close()


def test_mutated_immutable_contract_is_rejected(tmp_path,bus):
    p=publisher(tmp_path,bus)
    try:
        (p.output/'contract.json').write_text('{}')
        with pytest.raises(ValueError):Reader(p.ref)
    finally:p.close()


def test_phase_validator_separates_application_deadline_and_real_performance(tmp_path,bus):
    from .test_closure_phase import response, validate
    p=publisher(tmp_path,bus)
    try:
        time.sleep(.06);p.publish();r=Reader(p.ref)
        evidence=r.receipt();value=response();value.update(timeout_sec=.04,wall_sec=.05,
                                                         application_deadline_evidence=evidence)
        assert validate(value).ok  # Constructed protocol evidence, not a physical run.
        default=deepcopy(value);default.pop('application_deadline_evidence')
        assert not validate(default).ok  # Default wall semantics remain unchanged.
        value['close_evidence']['close_final_state']['gripper']['left_object_normal_force_n']=0.
        assert not validate(value).ok  # A time mode cannot admit unloaded contact.
    finally:p.close()


@pytest.mark.parametrize('fault',['plan','timeout','wall','future_sample','owner'])
def test_receipt_never_accepts_changed_identity_or_deadline(tmp_path,bus,fault):
    p=publisher(tmp_path,bus)
    try:
        evidence=Reader(p.ref).receipt();kw=dict(plan_id='test',timeout_sec=.04,wall_sec=0.)
        if fault=='plan':kw['plan_id']='other'
        elif fault=='timeout':kw['timeout_sec']=40.
        elif fault=='wall':kw['wall_sec']=121.
        elif fault=='future_sample':evidence['sample']['producer_monotonic_ns']=evidence['observed_monotonic_ns']+1
        elif fault=='owner':evidence['sample']['contract_sha256']='0'*64
        with pytest.raises(ValueError):validate_receipt(evidence,**kw)
    finally:p.close()


@pytest.mark.parametrize('physical',[False,True])
def test_prediction_parent_preserves_wall_mode_and_cancels_expired_physical_request(tmp_path,bus,physical):
    from .prediction_process import PredictionProcess
    owner=object.__new__(PredictionProcess);owner.output=tmp_path/'worker';owner.output.mkdir()
    owner.lock=threading.Lock();owner.counter=0;owner.failure=None;owner.binding={'constructed':True}
    owner.closure_phase=True;owner.responses=queue.Queue();owner.process=NS(poll=lambda:None)
    seen=[];threads=[]
    def send(row):
        request=json.loads(Path(row['request']['path']).read_text());seen.append(request)
        def reply():
            if physical:
                bus.advance(bus.now_ns+40_000_000)
                end=time.monotonic()+1.
                while not Path(request['cancel_path']).exists() and time.monotonic()<end:time.sleep(.001)
            result=write_new(owner.output/'mock_response.json',dict(phase_ok=False,failure_code='CONSTRUCTED_ONLY'))
            owner.responses.put(dict(kind='result',index=1,binding=owner.binding,response=result))
        t=threading.Thread(target=reply);threads.append(t);t.start()
    owner.writer=NS(send=send,failure=None)
    kw=(dict(task_clock=bus.task_clock,resource_deadline_ns=time.monotonic_ns()+2_000_000_000,
             source_deadline_ns=bus.now_ns+40_000_000) if physical else {})
    result=owner.evaluate(dict(plan_id='test'),now_sec=1.25,timeout_sec=.04,
                          output=tmp_path/'prediction',cancel_requested=lambda:False,**kw)
    for t in threads:t.join(1.)
    assert result['phase_ok'] is False and len(seen)==1
    if physical:
        assert json.loads((owner.output/'cancel_001.json').read_text())['reason']=='physical_application_deadline'
        assert Reader(seen[0]['task_budget']).expired()
    else:assert 'task_budget' not in seen[0] and not (owner.output/'cancel_001.json').exists()


def test_every_read_is_coherent_and_readonly_during_concurrent_parent_updates(tmp_path,bus):
    p=publisher(tmp_path,bus,timeout=40.);r=Reader(p.ref);errors=[];start=bus.now_ns
    def update():
        try:
            for _ in range(100):
                bus.advance(bus.now_ns+2_000_000);p.publish()
        except BaseException as exc:errors.append(exc)
    t=threading.Thread(target=update);t.start()
    try:
        with pytest.raises(TypeError):r.mapping[0]=0
        for _ in range(2000):
            row=r.sample()
            assert row['source_ns']==start+(row['sequence']-1)*2_000_000
        t.join(2.);assert not t.is_alive() and not errors
        assert r.sample()['sequence']==101
    finally:t.join(2.);r.close();p.close()


def test_clock_lock_stall_fails_closed_instead_of_waiting_indefinitely(tmp_path,bus):
    p=publisher(tmp_path,bus);r=Reader(p.ref)
    try:
        fcntl.flock(p.fd,fcntl.LOCK_EX)
        with pytest.raises(ValueError,match='lock heartbeat stalled'):r.sample()
    finally:fcntl.flock(p.fd,fcntl.LOCK_UN);r.close();p.close()


def test_per_step_read_does_not_reopen_diagnostic_json(tmp_path,bus):
    p=publisher(tmp_path,bus);r=Reader(p.ref)
    try:
        (p.output/'current.json').unlink()
        assert not r.expired()
        bus.advance(bus.now_ns+40_000_000);p.publish()
        assert r.expired()
    finally:r.close();p.close()
