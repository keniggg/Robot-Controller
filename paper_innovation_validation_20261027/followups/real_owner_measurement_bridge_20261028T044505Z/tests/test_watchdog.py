import os,threading,time,unittest
from pathlib import Path
from bridge_common import FixtureOwner,make_host,settle
class Watchdog(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def test_cutoff_n_preserves_last_inflight_trace(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h);self.assertEqual(r['source']['source_started'],1);self.assertEqual(r['source']['source_complete'],1);self.assertEqual(r['cutoff_reason'],'source_budget');self.assertLessEqual(r['admission_cutoff'],r['terminal_monotonic'])
    def test_admission_time_limit_even_without_reads(self):
        h=make_host(self.base(),n=20,admission=.08,drain=.5);h.finish_owner_interval(readback=False);r=settle(h);self.assertEqual(r['source']['source_started'],0);self.assertEqual(r['cutoff_reason'],'duration_limit')
    def test_blocked_read_does_not_block_watchdog(self):
        release=threading.Event();o=FixtureOwner(release=release);h=make_host(self.base(),owner=o,n=1,inflight=.2,drain=.3);t=time.monotonic();h.start_driver();self.assertTrue(o.entered.wait(.5));r=settle(h);self.assertLess(time.monotonic()-t,1.2);self.assertEqual(r['state'],'FAILED');self.assertIn('inflight_timeout',r['failures']);self.assertTrue(h.binding.installed)
        release.set();h.driver.join(1);self.assertFalse(h.binding.installed)
    def test_unknown_publication_terminal_times_out(self):
        h=make_host(self.base(),n=1,drain=.2);h.read_once();h.finish_owner_interval(readback=False);r=settle(h);self.assertEqual(r['state'],'FAILED');self.assertIn('drain_timeout',r['failures'])
    def test_serialization_hang_outside_watchdog_lock(self):
        release=threading.Event();o=FixtureOwner();o.mode_depth_preset.advanced.block=release;h=make_host(self.base(),owner=o,n=10,admission=.05,inflight=.2);h.start_driver();r=settle(h);self.assertEqual(r['state'],'FAILED');self.assertIn('inflight_timeout',r['failures']);release.set();h.driver.join(1)
    def test_late_owner_completion_cannot_make_success(self):
        release=threading.Event();h=make_host(self.base(),owner=FixtureOwner(release=release),n=1,inflight=.15);h.start_driver();r=settle(h);release.set();h.driver.join(1);self.assertEqual(h.wait(0)['state'],'FAILED');self.assertFalse(list(Path(h.permit.output).rglob('*SEAL*')))
