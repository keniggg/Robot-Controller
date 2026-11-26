import json,os,time,unittest
from pathlib import Path
from bridge_common import make_host,settle
from bridge_contract import Limits
from async_writer import AsyncWriter
from wire_packet import freeze
class WriterBounds(unittest.TestCase):
    def base(self):
        p=Path(os.environ['TEST_OUTPUT'])/self._testMethodName;p.mkdir();return p
    def test_bounded_queue_drops_without_blocking_owner(self):
        h=make_host(self.base(),n=5,queue_items=2,writer_fault='stall_before_read',drain=.25)
        t=time.monotonic();rid,value=h.read_once();elapsed=time.monotonic()-t
        self.assertIs(value,h.binding.owner.returned);self.assertLess(elapsed,1.)
        h.finish_owner_interval(readback=False);r=settle(h);self.assertEqual(r['state'],'FAILED');self.assertGreater(r['writer']['observer_dropped'],0)
    def test_event_byte_limit_refuses_before_queue(self):
        with self.assertRaises(ValueError):freeze({'event':'x','data':'a'*1000},maximum=50)
    def test_child_writer_error_no_success_seal(self):
        h=make_host(self.base(),n=1,writer_fault='fail_write');h.start_driver();r=settle(h);self.assertEqual(r['state'],'FAILED');self.assertFalse(list(Path(h.permit.output).rglob('*SEAL*')))
    def test_stalled_writer_killed_after_bounded_drain(self):
        h=make_host(self.base(),n=1,writer_fault='late_close',drain=.35);t=time.monotonic();h.start_driver();r=settle(h);self.assertLess(time.monotonic()-t,2.);self.assertEqual(r['state'],'FAILED');self.assertIn('drain_timeout',r['failures'])
    def test_source_observer_writer_counters_separate(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h);w=r['writer'];self.assertEqual(r['source']['source_started'],1);self.assertGreater(w['observer_received'],1);self.assertEqual(w['writer_events_written'],w['observer_enqueued']);self.assertTrue(w['observer_conserved']);self.assertTrue(w['writer_conserved'])
    def test_child_never_creates_success_seal(self):
        h=make_host(self.base(),n=1);h.start_driver();settle(h)
        p=Path(h.permit.output)/'payload/PAYLOAD_CLOSED.json';self.assertFalse(json.loads(p.read_text())['success_seal']);self.assertFalse(list(p.parent.glob('*SEAL*')))
