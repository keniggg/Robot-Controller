"""Transport tests only; constructed messages are not physics/grasp evidence."""
import io
import struct
import pytest
from simulation_validation.node_pipe import OrderedWriter, read_frame, write_all


def test_framing_preserves_large_ros_bytes_exactly_with_short_reads_and_writes():
    class ShortWrites(io.BytesIO):
        def write(self,b):return super().write(b[:37])
    class ShortReads(io.BytesIO):
        def read(self,n=-1):return super().read(min(n,53))
    stream=ShortWrites();writer=OrderedWriter(stream)
    raw=bytes(range(256))*8192
    writer.send(dict(kind='message',source_stamp_ns=1793970213140278091),raw)
    writer.send(dict(kind='clock',source_ns=1793970213140278092))
    writer.close()
    reader=ShortReads(stream.getvalue())
    header,payload=read_frame(reader)
    assert payload==raw and header['source_stamp_ns']==1793970213140278091
    assert header['wire_sequence']==1
    header,payload=read_frame(reader)
    assert payload==b'' and header['wire_sequence']==2
    assert writer.metrics()['sent']==2 and writer.metrics()['pending_bytes']==0


def test_pipe_bounds_and_truncation_fail_without_fabricating_message():
    with pytest.raises(ValueError):read_frame(io.BytesIO(struct.pack('!I',2**31)))
    with pytest.raises(EOFError):read_frame(io.BytesIO(b'\x00\x00'))
    writer=OrderedWriter(io.BytesIO(),max_bytes=256)
    try:
        with pytest.raises(RuntimeError,match='BYTE_BUDGET'):writer.send(dict(kind='message'),b'x'*1024)
        with pytest.raises(ValueError):writer.send(dict(value=float('nan')))
        assert writer.count==0
    finally:writer.close()


def test_zero_write_is_failure():
    class Zero:
        def write(self,b):return 0
    with pytest.raises(BrokenPipeError):write_all(Zero(),b'original bytes')


def test_original_perception_process_isolated_startup_and_clean_stop(tmp_path):
    import time
    from simulation_validation.async_transport import AsyncTransport
    from simulation_validation.perception_process import PerceptionProcess
    from std_msgs.msg import String
    bus=AsyncTransport({},1793970213140278091).install();peer=None
    try:
        peer=PerceptionProcess(bus,tmp_path/'perception')
        seen=[]
        bus.subscriber('/perception/unknown/detector_status',String,lambda msg:seen.append(msg.data))
        bus.start_async()
        bus.advance(bus.now_ns+123456789);peer.advance()
        bus.set_parameter('/grasp/near_field_active',True)
        deadline=time.monotonic()+2.
        while not seen and time.monotonic()<deadline:time.sleep(.01)
        assert seen and peer.process.poll() is None
        peer.close()
        import json
        result=json.loads((tmp_path/'perception/child_results.json').read_text())
        runtime=json.loads((tmp_path/'perception/runtime.json').read_text())
        assert result['failure'] is None and result['last_source_ns']==bus.now_ns
        assert result['physical_steps']==0 and runtime['opencv_threads']==1
        assert '/alicia_d/accepted_joint_states' in {r['topic'] for r in runtime['subscribers']}
        assert peer.process.returncode==0
    finally:
        if peer:peer.close()
        bus.close()
