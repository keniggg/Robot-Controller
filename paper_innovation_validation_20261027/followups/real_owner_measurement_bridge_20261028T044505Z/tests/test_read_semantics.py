import os,unittest
from pathlib import Path
from bridge_common import FixtureOwner,make_host,settle,FixtureError
class ReadSemantics(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def finish(self,h):h.finish_owner_interval(readback=False);return settle(h)
    def test_original_return_object_is_unchanged(self):
        h=make_host(self.base(),n=1);rid,value=h.read_once();self.assertIs(value,h.binding.owner.returned);h.publish_returned(rid,value);self.assertEqual(self.finish(h)['state'],'MEASUREMENT_CLOSED')
    def test_original_exception_identity_survives_bridge(self):
        o=FixtureOwner(fail='filter');h=make_host(self.base(),owner=o,n=1)
        try:h.read_once();self.fail('must raise')
        except FixtureError as exc:self.assertIs(exc,o.error)
        r=self.finish(h);self.assertEqual(r['source']['errors_after_filter_entry'],1);self.assertEqual(r['state'],'FAILED')
    def test_read_error_after_complete_is_not_success(self):
        o=FixtureOwner(fail='after_complete');h=make_host(self.base(),owner=o,n=1)
        with self.assertRaises(FixtureError):h.read_once()
        r=self.finish(h);self.assertEqual(r['source']['source_errors'],1);self.assertEqual(r['source']['source_complete'],0)
    def test_wait_error_is_distinct_from_after_filter_error(self):
        h=make_host(self.base(),owner=FixtureOwner(fail='wait'),n=1)
        with self.assertRaises(FixtureError):h.read_once()
        r=self.finish(h);self.assertEqual(r['source']['filter_entered_reads'],0)
    def test_observer_exception_cannot_replace_return(self):
        h=make_host(self.base(),n=1);h.bridge.stage=lambda *a,**k: (_ for _ in ()).throw(RuntimeError('SYNTHETIC observer failure'))
        rid,value=h.read_once();self.assertIs(value,h.binding.owner.returned);h.publish_returned(rid,value);self.assertEqual(self.finish(h)['state'],'FAILED')
    def test_observer_exception_cannot_replace_original_error(self):
        o=FixtureOwner(fail='filter');h=make_host(self.base(),owner=o,n=1);h.bridge.stage=lambda *a,**k: (_ for _ in ()).throw(SystemExit('SYNTHETIC bridge failure'))
        try:h.read_once();self.fail('missing source error')
        except FixtureError as exc:self.assertIs(exc,o.error)
        self.assertEqual(self.finish(h)['state'],'FAILED')
    def test_gate_computed_once_per_read(self):
        h=make_host(self.base(),n=2);h.start_driver();r=settle(h);self.assertEqual(h.binding.owner.provider_calls,2);self.assertEqual(r['source']['source_started'],2)
    def test_original_false_gate_not_overridden(self):
        o=FixtureOwner();o.gate=False;h=make_host(self.base(),owner=o,n=1);h.start_driver();r=settle(h);self.assertIn('original_stationary_qualification_lost',r['failures']);self.assertFalse(o.gate)
    def test_cleanup_exception_preserved(self):
        o=FixtureOwner(fail='cleanup');h=make_host(self.base(),owner=o,n=1)
        try:h.read_once();self.fail('cleanup must raise')
        except FixtureError as exc:self.assertIs(exc,o.error)
        self.assertEqual(self.finish(h)['state'],'FAILED')
