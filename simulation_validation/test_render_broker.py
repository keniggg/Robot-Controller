"""Finite lease/order tests; synthetic worker reports are never acceptance evidence."""
import time
import threading
import pytest
from .gpu_wire import atom, loads
from .render_broker import Store
from .render_wire import scene_key
from .test_render_wire import request, reply, report


def make_store(tmp_path):
    physics = tmp_path/'case/physics'; physics.mkdir(parents=True)
    root = physics/'render_channel'; root.mkdir(); output = tmp_path/'broker'; output.mkdir()
    session = dict(session_id='render-'+'1'*32, physics_output=str(physics), max_frames=2,
                   lifetime_sec=60, worker_files={'reviewed.py': 'f'*64})
    store = Store(session, output)
    worker = store.register(dict(session_id=session['session_id'], files=session['worker_files'], renderer=report()))['worker_id']
    job = request(time.monotonic_ns()); job['model_sha256'] = '4'*64
    manifest = dict(files={'model.xml': '4'*64}, model_sha256='4'*64, state_size=3, state_spec=8191)
    job['scene_sha256'] = scene_key(manifest)
    atom(root/'binding.json', dict(session_id=session['session_id'], run_id=job['run_id'],
        scene_sha256=job['scene_sha256'], manifest=manifest, archive_sha256='a'*64, archive_bytes=5))
    path = root/'000000'; path.mkdir(); atom(path/'request.json', job)
    return store, worker, job, path


@pytest.mark.parametrize('new_codec', [False, True])
def test_single_claim_no_reissue_or_duplicate_result(tmp_path, new_codec):
    store, worker, job, path = make_store(tmp_path)
    assert store.next_job(worker)['job'] == job
    assert loads((path.parent/'worker_status.json').read_bytes())['worker_id'] == worker
    with pytest.raises(ValueError): store.next_job(worker)
    with pytest.raises(ValueError): store.result('foreign-worker', reply(job, worker))
    value = reply(job, worker)
    if new_codec:
        from .render_wire_v2 import encode_pixels
        from .test_render_wire import pixels
        value.update(encode_pixels(*pixels()))
    errors = []
    def consume():
        from .gpu_wire import sha
        from .render_wire_v2 import identity, validate_reply
        try:
            until = time.monotonic()+5
            while not (path/'response.json').exists():
                if time.monotonic()>until: raise TimeoutError('test response absent')
                time.sleep(.001)
            raw = (path/'response.json').read_bytes(); incoming = loads(raw)
            validate_reply(incoming, job, worker)
            atom(path/'consumed.json',dict(identity(job),worker_id=worker,
                pixels_sha256=incoming['pixels_sha256'],response_sha256=sha(raw),
                received_monotonic_ns=time.monotonic_ns()))
        except BaseException as exc: errors.append(exc)
    consumer = threading.Thread(target=consume); consumer.start()
    assert store.result(worker, value)['accepted']
    consumer.join(5); assert not consumer.is_alive() and not errors
    assert (path/'response.json').exists()
    with pytest.raises(ValueError): store.result(worker, reply(job, worker))
    assert store.next_job(worker) is None
    store.close()
    assert loads((path.parent/'worker_status.json').read_bytes())['status'] == 'stopped'
    with pytest.raises(ValueError): store.next_job(worker)


@pytest.mark.parametrize('reason', ['expired', 'cancelled', 'future'])
def test_unclaimable_source_time_stops(tmp_path, reason):
    store, worker, job, path = make_store(tmp_path)
    if reason == 'expired': job['created_monotonic_ns'] -= 3_000_000_000; job['deadline_monotonic_ns'] -= 3_000_000_000
    elif reason == 'future': job['created_monotonic_ns'] += 3_000_000_000; job['deadline_monotonic_ns'] += 3_000_000_000
    else: atom(path/'cancelled.json', {})
    atom(path/'request.json', job)
    with pytest.raises(ValueError): store.next_job(worker)
    assert not (path/'response.json').exists(); store.close()


@pytest.mark.parametrize('reason', ['expired', 'cancelled'])
def test_late_result_is_not_published_or_retimed(tmp_path, reason):
    store, worker, job, path = make_store(tmp_path); store.next_job(worker)
    if reason == 'expired': store.current[1]['deadline_monotonic_ns'] = time.monotonic_ns()-1
    else: atom(path/'cancelled.json', {})
    assert not store.result(worker, reply(job, worker))['accepted']
    assert not (path/'response.json').exists(); assert store.failed; store.close()


def test_registration_requires_reviewed_sources_and_single_worker(tmp_path):
    output = tmp_path/'broker'; output.mkdir()
    s = dict(session_id='render-'+'1'*32, physics_output=str(tmp_path/'physics'), max_frames=2, lifetime_sec=60, worker_files={'a': 'b'})
    store = Store(s, output)
    with pytest.raises(ValueError): store.register(dict(session_id=s['session_id'], files={'a': 'c'}, renderer=report()))
    r = dict(session_id=s['session_id'], files={'a': 'b'}, renderer=report()); store.register(r)
    with pytest.raises(ValueError): store.register(r)
    store.close()
