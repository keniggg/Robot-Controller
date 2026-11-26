"""Constructed scheduling/serialization contrasts; zero physical steps."""
import io
import threading
import time
from types import SimpleNamespace
import pytest

from simulation_validation.async_transport import AsyncTransport
from simulation_validation.connection_transport import ConnectionTransport
from simulation_validation.replay import original_module


def raw(message):
    stream=io.BytesIO();message.serialize(stream);return stream.getvalue()


def original_reference_check(bus, message):
    module=original_module('_simulation_original_freshness_check',
        'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    return module.MotionGateway._fresh_named_reference(SimpleNamespace(),message,'sdk_measured',['Joint1'])


@pytest.mark.parametrize('transport,independent',[(AsyncTransport,False),(ConnectionTransport,True)])
def test_unrelated_wait_reproduces_global_staleness_without_changing_gate(transport,independent):
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    bus=transport({},1_000_000_000,minimum_delivery_delay_ns=2_000_000).install()
    entered=threading.Event();release=threading.Event();fresh=threading.Event();seen=[]
    old=JointState();old.header.stamp=bus.rospy.Time(1);old.header.frame_id='sdk_measured';old.name=['Joint1'];old.position=[.1]
    current=[old]
    try:
        with bus.node('/planning_node'):
            bus.subscriber('/slow',String,lambda message:(entered.set(),release.wait(2.)))
        def receive(message):
            current[0]=message;seen.append((raw(message),message._connection_header['callerid']));fresh.set()
        with bus.node('/feedback_consumer'):bus.subscriber('/feedback',JointState,receive)
        with bus.node('/actual_publisher'):
            slow=bus.publisher('/slow',String);feedback=bus.publisher('/feedback',JointState)
        bus.start_async();slow.publish(String('constructed blocking callback'));bus.advance(1_002_000_000)
        assert entered.wait(.5)
        bus.advance(1_700_000_000)
        new=JointState();new.header.stamp=bus.rospy.Time(1,700_000_000);new.header.frame_id='sdk_measured';new.name=['Joint1'];new.position=[.2]
        expected=raw(new);feedback.publish(new);new.position=[999.]
        bus.advance(1_702_000_000)
        if independent:
            assert fresh.wait(.5)
            assert original_reference_check(bus,current[0])==[.2]
        else:
            assert not fresh.wait(.05)
            with pytest.raises(ValueError,match='stale or future'):original_reference_check(bus,current[0])
        release.set();assert fresh.wait(.5)
        assert seen==[(expected,'/actual_publisher')]
        assert not bus.background_failures
    finally:release.set();bus.close()


def test_same_topic_separate_nodes_progress_and_keep_fifo():
    from std_msgs.msg import String
    bus=ConnectionTransport({},1_000_000_000).install()
    entered=threading.Event();release=threading.Event();finished=threading.Event();seen=[]
    try:
        with bus.node('/slow_node'):bus.subscriber('/topic',String,lambda m:(entered.set(),release.wait(2.)))
        def accept(message):
            seen.append((message.data,bus.rospy.get_name(),message._connection_header['callerid']))
            if len(seen)==12:finished.set()
        with bus.node('/fast_node'):bus.subscriber('/topic',String,accept)
        with bus.node('/publisher'):pub=bus.publisher('/topic',String)
        bus.start_async()
        for i in range(12):pub.publish(String(str(i)))
        assert entered.wait(.5) and finished.wait(.5)
        assert seen==[(str(i),'/fast_node','/publisher') for i in range(12)]
        assert not release.is_set()
    finally:release.set();bus.close()


def test_delay_and_original_future_rejection_remain():
    from sensor_msgs.msg import JointState
    bus=ConnectionTransport({},1_000_000_000,minimum_delivery_delay_ns=2_000_000).install()
    received=threading.Event();seen=[]
    try:
        bus.subscriber('/data',JointState,lambda m:(seen.append(m),received.set()))
        pub=bus.publisher('/data',JointState);bus.start_async()
        message=JointState();message.header.stamp=bus.rospy.Time(2);message.header.frame_id='sdk_measured';message.name=['Joint1'];message.position=[.1]
        expected=raw(message);pub.publish(message)
        assert not received.wait(.02)
        bus.advance(1_001_999_999);assert not received.wait(.02)
        bus.advance(1_002_000_000);assert received.wait(.5)
        assert raw(seen[0])==expected
        with pytest.raises(ValueError,match='stale or future'):original_reference_check(bus,seen[0])
    finally:bus.close()


def test_queue_limit_rejects_without_discarding_pending_input():
    from std_msgs.msg import String
    bus=ConnectionTransport({},1_000_000_000).install();release=threading.Event();entered=threading.Event()
    try:
        bus.MAX_IN_FLIGHT=1
        bus.subscriber('/topic',String,lambda m:(entered.set(),release.wait(2.)))
        pub=bus.publisher('/topic',String);bus.connection_delivery=True
        pub.publish(String('first'));assert bus.drain()==1 and entered.wait(.5)
        pub.publish(String('second'))
        with pytest.raises(RuntimeError,match='QUEUE_OVERFLOW'):bus.drain()
        assert len(bus.pending)==1 and bus.in_flight==1
    finally:release.set();bus.close()


def test_callback_failure_is_reported_as_original_failure():
    from std_msgs.msg import String
    bus=ConnectionTransport({},1_000_000_000).install()
    def fail(message):raise ValueError('constructed original callback error')
    try:
        bus.subscriber('/topic',String,fail);pub=bus.publisher('/topic',String);bus.start_async();pub.publish(String('x'))
        end=time.monotonic()+.5
        while not bus.background_failures and time.monotonic()<end:time.sleep(.001)
        assert bus.background_failures[0]['message']=='constructed original callback error'
        assert bus.delivery_errors[0]['topic']=='/topic'
        assert bus.delivery_report()['connections'][0]['messages_completed']==0
    finally:bus.close()


@pytest.mark.parametrize('connections', [1, 96])
def test_idle_connections_block_without_polling_and_shutdown_wakes_all(connections):
    from std_msgs.msg import String
    bus=ConnectionTransport({},1_000_000_000).install()
    seen=[];calls=[];closed=False
    try:
        for i in range(connections):
            with bus.node('/consumer_%d'%i):
                bus.subscriber('/data',String,lambda m:seen.append(m.data))
        pub=bus.publisher('/data',String);bus.connection_delivery=True
        pub.publish(String('first'));bus.drain()
        end=time.monotonic()+2
        while bus.in_flight and time.monotonic()<end:time.sleep(.001)
        assert len(seen)==connections and bus.in_flight==0
        # Each real queue's next receive must wait once, until data or close.
        for channel,_ in bus.connections.values():
            original=channel.get
            def counted(*a,_original=original,**kw):
                calls.append(kw.get('timeout'));return _original(*a,**kw)
            channel.get=counted
        pub.publish(String('second'));bus.drain()
        end=time.monotonic()+2
        while (bus.in_flight or len(calls)<connections) and time.monotonic()<end:time.sleep(.001)
        before=len(calls);time.sleep(.065)
        assert len(calls)==before and calls and all(t is None for t in calls)
        assert seen.count('second')==connections
        bus.close();closed=True
        assert all(not t.is_alive() for t in bus.workers)
        assert not bus.background_failures and bus.in_flight==0
    finally:
        if not closed:bus.close()


def test_shutdown_with_full_queue_does_not_wait_to_enqueue_sentinel():
    from std_msgs.msg import String
    bus=ConnectionTransport({},1_000_000_000).install()
    bus.MAX_IN_FLIGHT=2
    release=threading.Event();entered=threading.Event();closed=False
    try:
        bus.subscriber('/data',String,lambda m:(entered.set(),release.wait(2.)))
        pub=bus.publisher('/data',String);bus.connection_delivery=True
        pub.publish(String('active'));bus.drain();assert entered.wait(.5)
        channel,_=next(iter(bus.connections.values()))
        # At stop, pending work is retained as incomplete; it is not executed.
        channel.put_nowait(None);channel.put_nowait(None)
        timer=threading.Timer(.02,release.set);timer.start()
        start=time.monotonic();bus.close();closed=True;timer.join()
        assert time.monotonic()-start<.5
        assert all(not t.is_alive() for t in bus.workers)
    finally:
        release.set()
        if not closed:bus.close()
