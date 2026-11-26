"""Constructed scheduling cases; no physical or grasp success claims."""
import pytest
from simulation_validation.sensor_delivery import BracketedSensorDelivery


def test_packet_waits_for_real_bracket_without_refreshing_or_repetition():
    events=[];queue=BracketedSensorDelivery(events.append)
    packet=({'pixels':object()},{'stamp_ns':150_000_000})
    queue.accept_feedback(100_000_000);queue.offer(packet)
    assert queue.ready(150_000_000)==[]
    queue.offer(packet);assert len(queue.pending)==1
    queue.accept_feedback(200_000_000)
    assert queue.ready(200_000_000)==[packet]
    assert packet[1]['stamp_ns']==150_000_000
    assert queue.ready(300_000_000)==[]
    assert events[-1]['simulation_delay_sec']==.05
    assert not events[-1]['source_timestamp_refreshed']


def test_missing_early_feedback_is_logged_and_never_invented():
    events=[];queue=BracketedSensorDelivery(events.append)
    queue.offer(({},dict(stamp_ns=50)));assert queue.ready(100)==[]
    queue.accept_feedback(100)
    assert queue.ready(100)==[]
    assert events[-1]['event']=='unbracketable_initial_capture'
    assert not events[-1]['delivered']


def test_reversal_future_feedback_and_bounded_queue_fail_closed():
    queue=BracketedSensorDelivery(lambda row:None,capacity=1)
    queue.offer(({},dict(stamp_ns=150)))
    with pytest.raises(ValueError,match='reversed'):queue.offer(({},dict(stamp_ns=140)))
    with pytest.raises(RuntimeError,match='OVERFLOW'):queue.offer(({},dict(stamp_ns=160)))
    queue.accept_feedback(100)
    with pytest.raises(ValueError,match='advance'):queue.accept_feedback(90)
    queue.accept_feedback(200)
    with pytest.raises(ValueError,match='future'):queue.ready(180)
