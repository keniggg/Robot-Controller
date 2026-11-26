"""Scheduling regression; constructed clocks/messages, not physical success."""
import threading
import time
import pytest

from simulation_validation.async_transport import AsyncTransport
from simulation_validation.transport import SimulationShutdown, ReplayTransport


def test_simulated_latency_waits_for_physics_and_preserves_future_header_bytes():
    import io
    from geometry_msgs.msg import PoseStamped
    bus=AsyncTransport({},2_000_000_000,minimum_delivery_delay_ns=2_000_000).install()
    received=[]
    try:
        def record(message):
            out=io.BytesIO();message.serialize(out)
            received.append((bus.now_ns,message.header.stamp.to_nsec(),out.getvalue()))
        bus.subscriber('/data',PoseStamped,record)
        pub=bus.publisher('/data',PoseStamped)
        message=PoseStamped();message.header.stamp=bus.rospy.Time(3,137)
        original=io.BytesIO();message.serialize(original)
        pub.publish(message)
        assert bus.drain()==0 and received==[]
        bus.advance(2_001_999_999);assert bus.drain()==0
        bus.advance(2_002_000_000);assert bus.drain()==1
        assert received==[(2_002_000_000,3_000_000_137,original.getvalue())]
        # Latency is not chosen using the header and does not make a genuinely
        # future timestamp valid. The unchanged consumer must still reject it.
        assert received[0][0]-received[0][1]<0
    finally:bus.close()


@pytest.mark.parametrize('latency',[-1,1_000_000_001,True,float('nan')])
def test_unbounded_or_invalid_latency_is_rejected(latency):
    with pytest.raises(ValueError):AsyncTransport({},1,minimum_delivery_delay_ns=latency)


def test_original_rgbd_wait_timeout_does_not_freeze_with_source_clock():
    from alicia_flexible_grasp.vision.rgbd_snapshot import SynchronizedRgbdBuffer
    bus=AsyncTransport({},1_000_000_000).install()
    try:
        bus.bind_module_clocks()
        frames=SynchronizedRgbdBuffer(source_clock_ns=lambda:bus.now_ns)
        started=time.monotonic()
        samples=frames.wait_for_samples(3,.05,require_mask=False,max_age_sec=1.)
        assert not samples
        assert .04<=time.monotonic()-started<.5
        assert bus.now_ns==1_000_000_000
    finally:bus.close()


def test_waiting_timer_does_not_own_physics_clock_or_block_other_callbacks():
    from std_msgs.msg import String
    bus=AsyncTransport({},1_000_000_000).install()
    entered=threading.Event();finished=threading.Event();received=threading.Event()
    try:
        def timer(event):
            entered.set();bus.rospy.sleep(.1);finished.set()
        bus.rospy.Timer(bus.rospy.Duration(.1),timer)
        bus.rospy.Subscriber('/data',String,lambda msg:received.set())
        pub=bus.rospy.Publisher('/data',String)
        bus.start_async();bus.advance(1_100_000_000)
        assert entered.wait(.5)
        pub.publish(String('independent source sample'))
        assert received.wait(.5) and not finished.is_set()
        bus.advance(1_210_000_000)
        assert finished.wait(.5)
        assert not bus.background_failures
    finally:bus.close()


def test_disposable_close_retains_local_boundaries_for_late_source_worker():
    """The worker deliberately outlives close; it must not reach ROS discovery."""
    import rospy
    from std_srvs.srv import Trigger
    original_wait=rospy.wait_for_service
    bus=AsyncTransport({},1_000_000_000).install()
    release=threading.Event();seen=[]
    def late_source_call():
        release.wait(2.)
        try:rospy.wait_for_service('/unavailable_source_service',timeout=.01)
        except BaseException as exc:seen.append(type(exc))
    worker=threading.Thread(target=late_source_call,daemon=True)
    worker.start()
    try:
        bus.close(restore=False)
        assert rospy.wait_for_service is not original_wait
        release.set();worker.join(.5)
        assert not worker.is_alive() and seen==[SimulationShutdown]
        with pytest.raises(SimulationShutdown):
            rospy.ServiceProxy('/late_service',Trigger)()
        assert not bus.unavailable_services
    finally:
        release.set();worker.join(.5)
        # Restore only this unit-test fixture, after all its workers joined.
        ReplayTransport.close(bus)
    assert rospy.wait_for_service is original_wait


def test_shutdown_cancellation_is_separate_from_unexpected_worker_failure():
    bus=AsyncTransport({},1_000_000_000).install()
    try:
        assert not bus.record_shutdown('worker',SimulationShutdown('unexpected'))
        bus.stop_requested=True
        assert bus.record_shutdown('worker',SimulationShutdown('cancelled'))
        assert not bus.record_shutdown('worker',ValueError('actual bug'))
        assert len(bus.shutdown_cancellations)==1
    finally:bus.close()
