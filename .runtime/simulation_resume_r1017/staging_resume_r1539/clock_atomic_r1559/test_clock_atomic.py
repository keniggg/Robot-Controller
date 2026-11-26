"""Deterministic split-publication replay; constructed clocks, zero physics steps."""
from contextlib import contextmanager
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest
from simulation_validation.async_transport import AsyncTransport as Baseline
from simulation_validation.completion_source_poll import _Scope, CompletionPollError

D = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('simulation_validation._clock_atomic_candidate', D/'async_transport_atomic.py')
candidate = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = candidate
spec.loader.exec_module(candidate)


def install(cls, output, epoch=10_000_000_000, task_clock=True):
    kwargs = dict(task_clock_binding=dict(source_epoch_ns=epoch, monotonic_origin_ns=20_000_000_000),
                  task_clock_output=output) if task_clock else {}
    return cls({}, epoch, **kwargs).install()


def completion_scope(bus):
    wall = [time.monotonic()]
    started = bus.task_clock.monotonic()
    lease = NS(clock=bus.task_clock.monotonic, ros_now_ns=lambda:bus.rospy.Time.now().to_nsec(),
        local_deadline=started+1., outer_deadline=started+2.,
        model=NS(epoch_ns=bus.task_clock.binding['source_epoch_ns'], binding_id='constructed_binding'),
        template=NS(owner_token='constructed_owner', goal_token='constructed_goal'))
    node = NS(_physical_reference_lease=lease, _control_reference_epoch_ns=lease.model.epoch_ns)
    call = NS(node=node, lease=lease, wall_started=wall[0], adapter=NS(wall_clock=lambda:wall[0], budget=30.))
    return _Scope(call, lease, started, started+.5), wall


@contextmanager
def between_assignments(bus, value, monkeypatch):
    """Gate the real advance after now_ns changes, before ROS cache assignment."""
    entered = threading.Event()
    release = threading.Event()
    errors = []
    original = bus.rospy.rostime._set_rostime
    def gated(stamp):
        entered.set()
        if not release.wait(5.):
            raise TimeoutError('constructed source-publication gate exceeded five seconds')
        original(stamp)
    def advance():
        try:
            bus.advance(value)
        except BaseException as exc:
            errors.append(exc)
    with monkeypatch.context() as patch:
        patch.setattr(bus.rospy.rostime, '_set_rostime', gated)
        worker = threading.Thread(target=advance, name='constructed-clock-owner')
        worker.start()
        try:
            assert entered.wait(2.) and bus.now_ns == value
            yield
        finally:
            release.set()
            worker.join(2.)
            assert not worker.is_alive() and not errors


@pytest.mark.parametrize('variant', ['baseline', 'candidate'])
def test_gated_publication_reproduces_or_removes_original_mapping_failure(tmp_path, monkeypatch, variant):
    cls = Baseline if variant == 'baseline' else candidate.AsyncTransport
    bus = install(cls, tmp_path/'clock')
    try:
        scope, _ = completion_scope(bus)
        with between_assignments(bus, 10_002_000_000, monkeypatch):
            before = bus.rospy.Time.now().to_nsec()
            mono = bus.task_clock.monotonic()
            after = bus.rospy.Time.now().to_nsec()
            assert before == after == 10_000_000_000
            if variant == 'baseline':
                assert mono == pytest.approx(20.002, abs=1e-12)
                with pytest.raises(CompletionPollError, match='SIM_COMPLETION_SOURCE_CLOCK_MAPPING_CHANGED'):
                    scope.check()
                assert scope.brackets[-1]['intersection_low_sec'] == pytest.approx(.002, abs=1e-12)
            else:
                assert mono == 20. and scope.check() == 20.
        if variant == 'candidate':
            assert scope.check() == pytest.approx(20.002, abs=1e-12)
            assert scope.report()['mapping_tolerance_sec'] == 1e-6
            assert scope.deadline == scope.started+.5
            assert scope.call.adapter.budget == 30.
    finally:
        bus.close()


@pytest.mark.parametrize('epoch', [9_999_000_000, 1_794_655_630_999_500_000])
def test_cross_second_public_getters_prior_aliases_and_restore(tmp_path, monkeypatch, epoch):
    import rospy
    from rospy import get_rostime as prior_top_rostime, get_time as prior_top_time
    from rospy.rostime import get_rostime as prior_module_rostime, get_time as prior_module_time
    prior_now = rospy.Time.now
    top_before = (rospy.get_time, rospy.get_rostime)
    module_before = (rospy.rostime.get_time, rospy.rostime.get_rostime, rospy.Time.now)
    host = (time.time, time.monotonic, time.perf_counter, time.sleep)
    bus = install(candidate.AsyncTransport, tmp_path/'clock', epoch)
    def readings(expected):
        clocks = (rospy.get_rostime, rospy.rostime.get_rostime, rospy.Time.now,
                  prior_top_rostime, prior_module_rostime, prior_now)
        assert [fn().to_nsec() for fn in clocks] == [expected]*len(clocks)
        floats = (rospy.get_time, rospy.rostime.get_time, prior_top_time, prior_module_time)
        assert [fn() for fn in floats] == [rospy.Time(expected//10**9, expected%10**9).to_sec()]*len(floats)
        assert bus.task_clock.monotonic_ns() == 20_000_000_000+expected-epoch
    try:
        readings(epoch)
        with between_assignments(bus, epoch+2_000_000, monkeypatch):
            readings(epoch)
        readings(epoch+2_000_000)
        assert module_before == (rospy.rostime.get_time, rospy.rostime.get_rostime, rospy.Time.now)
        assert host == (time.time, time.monotonic, time.perf_counter, time.sleep)
    finally:
        bus.close()
    assert top_before == (rospy.get_time, rospy.get_rostime)
    assert module_before == (rospy.rostime.get_time, rospy.rostime.get_rostime, rospy.Time.now)
    assert host == (time.time, time.monotonic, time.perf_counter, time.sleep)


def test_without_task_clock_source_proxy_uses_same_publication(tmp_path, monkeypatch):
    from alicia_flexible_grasp.robot import contracted_trajectory as module
    original_time = module.time
    bus = install(candidate.AsyncTransport, tmp_path/'unused', task_clock=False)
    try:
        bus.bind_module_clocks()
        with between_assignments(bus, 10_002_000_000, monkeypatch):
            assert module.time.time_ns() == bus.rospy.Time.now().to_nsec() == 10_000_000_000
            assert module.time.time() == bus.rospy.get_time() == 10.
            assert module.time.monotonic is time.monotonic
            assert module.time.perf_counter is time.perf_counter
        assert module.time.time_ns() == 10_002_000_000
    finally:
        bus.close()
    assert module.time is original_time


def test_owner_backwards_advance_remains_rejected_without_publishing(tmp_path):
    bus = install(candidate.AsyncTransport, tmp_path/'clock')
    try:
        bus.advance(10_002_000_000)
        with pytest.raises(ValueError, match='physics source clock cannot run backwards'):
            bus.advance(10_001_999_999)
        assert bus.now_ns == bus.rospy.Time.now().to_nsec() == 10_002_000_000
        assert bus.task_clock.monotonic_ns() == 20_002_000_000
    finally:
        bus.close()


@pytest.mark.parametrize('fault', ['mapping_drift', 'source_backwards', 'host_stalled'])
def test_genuine_clock_faults_still_rejected_by_unchanged_completion_guard(tmp_path, fault):
    bus = install(candidate.AsyncTransport, tmp_path/'clock')
    try:
        bus.advance(10_004_000_000)
        scope, wall = completion_scope(bus)
        if fault == 'mapping_drift':
            scope.lease.clock = lambda:bus.task_clock.monotonic()+.01
            reason = 'SIM_COMPLETION_SOURCE_CLOCK_MAPPING_CHANGED'
        elif fault == 'source_backwards':
            bus.rospy.rostime._set_rostime(bus.rospy.Time(10, 2_000_000))
            reason = 'SIM_COMPLETION_SOURCE_CLOCK_INVALID'
        else:
            wall[0] += 30.
            reason = 'SIM_COMPLETION_SOURCE_STALLED'
        with pytest.raises(CompletionPollError, match=reason):
            scope.check()
        assert scope.deadline == scope.started+.5 and scope.call.adapter.budget == 30.
    finally:
        bus.close()


def disposable_close_probe(output):
    import rospy
    bus = install(candidate.AsyncTransport, output/'clock')
    bus.advance(10_002_000_000)
    getters = (rospy.get_time, rospy.get_rostime, rospy.Time.now)
    bus.close(restore=False)
    assert getters == (rospy.get_time, rospy.get_rostime, rospy.Time.now)
    assert rospy.get_rostime().to_nsec() == rospy.Time.now().to_nsec() == 10_002_000_000
    assert bus.task_clock.monotonic_ns() == 20_002_000_000
    assert bus.task_clock.closed is True
    # This actual isolated disposable child exits without restoring global hooks.
    (output/'result.json').write_text(json.dumps(dict(passed=True, restore=False,
        hardware_connected=False, physical_steps=0, real_child_process=True))+'\n')


def test_disposable_child_close_retains_clock_until_exit(tmp_path):
    output = tmp_path/'disposable'
    output.mkdir()
    result = subprocess.run([sys.executable, '-B', str(Path(__file__)), '--disposable-close-probe', str(output)],
                            capture_output=True, text=True, timeout=10.)
    assert result.returncode == 0, result.stdout+result.stderr
    assert json.loads((output/'result.json').read_bytes())['passed'] is True


if __name__ == '__main__':
    assert sys.argv[1] == '--disposable-close-probe' and len(sys.argv) == 3
    disposable_close_probe(Path(sys.argv[2]))
