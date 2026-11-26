"""Synthetic live-input delivery regressions; no CUDA inference or physics."""
import time

import pytest

from simulation_validation.gpu_status_input import deliver
from simulation_validation.gpu_wire import atom, loads, sha
from simulation_validation.test_gpu_channel import registered


def test_live_replacement_is_archived_without_refreshing_worker_time(tmp_path):
    channel,broker,worker=registered(tmp_path)
    source=tmp_path/'broker/worker_status.json'
    old=source.read_bytes();broker.next_job(worker);new=source.read_bytes()
    assert old!=new
    assert deliver(channel.session_path,channel.output)
    assert channel.health()==loads(new)
    assert not deliver(channel.session_path,channel.output)
    for raw in (old,new):assert (channel.output/'gpu_health_snapshots'/(sha(raw)+'.json')).read_bytes()==raw
    stale=loads(new);stale['received_monotonic_ns']=time.monotonic_ns()-7_000_000_000
    atom(source,stale);deliver(channel.session_path,channel.output)
    with pytest.raises(RuntimeError,match='NOT_FRESH'):channel.health()
    channel.close()


def test_cross_session_and_redirected_input_rejected(tmp_path):
    channel,broker,worker=registered(tmp_path)
    source=tmp_path/'broker/worker_status.json';status=loads(source.read_bytes())
    status['session_id']='gpu-'+'f'*32;atom(source,status)
    with pytest.raises(ValueError,match='foreign'):deliver(channel.session_path,channel.output)
    status['session_id']=channel.session['session_id'];atom(source,status)
    destination=channel.output/'gpu_worker_status.json';destination.unlink();destination.symlink_to(source)
    with pytest.raises(ValueError,match='symlink'):deliver(channel.session_path,channel.output)
    channel.close()
