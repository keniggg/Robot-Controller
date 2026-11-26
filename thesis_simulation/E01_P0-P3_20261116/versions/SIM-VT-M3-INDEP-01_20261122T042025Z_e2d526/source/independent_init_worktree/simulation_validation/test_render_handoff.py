"""Actual spool/consumer validation contracts with synthetic frames; zero GPU/physics claims."""
import threading
import time
import zlib

import pytest

from .gpu_wire import atom, loads, sha
from .render_handoff import validate_metadata, wait_validated_receipt
from .render_wire_v2 import encode_pixels, identity
from .test_render_wire import pixels, reply, report, request


@pytest.mark.parametrize('field,value',[('worker_id','other'),('stamp_ns',1),
    ('encoding','lossy'),('pixels_sha256','bad'),('pixels_b64',[]),
    ('encode_sec',-1),('render_sec',float('nan')),('extra','field')])
def test_bounded_metadata_rejects_before_publication(field,value):
    job=request(); frame=reply(job); frame[field]=value
    with pytest.raises((ValueError,TypeError)):
        validate_metadata(frame,job,'synthetic-unit-worker')


@pytest.mark.parametrize('field',['frame_index','stamp_ns','pixels_sha256','response_sha256',
                                  'worker_id','received_monotonic_ns'])
def test_receipt_must_bind_actual_response_source_and_time(tmp_path,field):
    job=request(time.monotonic_ns()); frame=reply(job); published=time.monotonic_ns()
    receipt=dict(identity(job),worker_id='synthetic-unit-worker',pixels_sha256=frame['pixels_sha256'],
        response_sha256='a'*64,received_monotonic_ns=time.monotonic_ns())
    receipt[field]=(receipt[field]+1 if field!='received_monotonic_ns' else job['deadline_monotonic_ns']+1) if isinstance(receipt[field],int) else 'wrong'
    atom(tmp_path/'consumed.json',receipt)
    with pytest.raises(ValueError):
        wait_validated_receipt(tmp_path,job,'synthetic-unit-worker',frame,'a'*64,published)


def test_no_receipt_does_not_count_as_delivery(tmp_path):
    job=request(time.monotonic_ns()); frame=reply(job)
    job['deadline_monotonic_ns']=time.monotonic_ns()+20_000_000
    with pytest.raises(TimeoutError):
        wait_validated_receipt(tmp_path,job,'synthetic-unit-worker',frame,'a'*64,time.monotonic_ns())


@pytest.mark.parametrize('corrupt',[False,True])
def test_bridge_waits_for_real_consumer_validation(tmp_path,corrupt):
    from .render_broker import Store
    from .test_render_channel import make_channel
    channel,data=make_channel(tmp_path)
    session=dict(channel.session,worker_files={'reviewed.py':'f'*64})
    store=Store(session,tmp_path/'broker')
    worker=store.register(dict(session_id=session['session_id'],files=session['worker_files'],renderer=report()))['worker_id']
    outcomes=[]; errors=[]
    def sender():
        try:
            until=time.monotonic()+5; value=None
            while value is None:
                if time.monotonic()>until:raise TimeoutError('test capture absent')
                value=store.next_job(worker)
                if value is None:time.sleep(.001)
            job=value['job'];frame=dict(reply(job,worker),**encode_pixels(*pixels()))
            if corrupt:frame['pixels_b64']='not base64!'
            outcomes.append(store.result(worker,frame))
        except BaseException as exc:errors.append(exc)
    sender_thread=threading.Thread(target=sender);sender_thread.start()
    before=data.state.tobytes()
    if corrupt:
        with pytest.raises((ValueError,zlib.error)):channel.capture(data,0,2,0)
    else:
        actual=channel.capture(data,0,2,0); expected=pixels()
        assert all(a.tobytes()==e.tobytes() for a,e in zip(actual,expected))
    sender_thread.join(5)
    assert not sender_thread.is_alive() and not errors
    assert outcomes[0]['accepted'] is (not corrupt)
    assert store.index==(0 if corrupt else 1) and data.state.tobytes()==before
    root=channel.root/'000000'
    if corrupt:assert not (root/'consumed.json').exists() and (root/'cancelled.json').exists()
    else:
        receipt=loads((root/'consumed.json').read_bytes())
        assert receipt['response_sha256']==sha((root/'response.json').read_bytes())
    channel.close();store.close()
