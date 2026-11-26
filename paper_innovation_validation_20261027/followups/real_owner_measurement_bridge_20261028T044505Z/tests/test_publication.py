import os,unittest
from pathlib import Path
from types import SimpleNamespace
from bridge_common import make_host,settle,FixtureError
class Publication(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def finish(self,h):h.finish_owner_interval(readback=False);return settle(h)
    def test_all_component_call_counts_are_recorded(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h)
        for k in ('rgb','depth_processed','aux'):
            self.assertEqual(r['source']['publication_'+k+'_begin'],1);self.assertEqual(r['source']['publication_'+k+'_complete'],1)
    def test_missing_component_vetoes_success(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once();h.binding.safe('publication','publish_begin',read_id=rid);h.binding.safe('publication','publish_complete',read_id=rid)
        self.assertIn('publication_components_missing',self.finish(h)['failures'])
    def test_drop_after_budget_cannot_keep_success(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once();self.assertEqual(h.bridge.cutoff_reason,'source_budget');h.binding.safe('publication','replaced_pending',read_id=rid)
        r=self.finish(h);self.assertEqual(r['state'],'FAILED');self.assertEqual(r['source']['source_complete'],1);self.assertEqual(r['source']['publication_dropped'],1)
    def test_publisher_exception_object_preserved(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once();error=FixtureError('SYNTHETIC original publication error')
        def fail(*args):raise error
        h.publishers['rgb']=fail
        try:h.publish_returned(rid,v);self.fail('expected')
        except FixtureError as exc:self.assertIs(exc,error)
        self.assertEqual(self.finish(h)['state'],'FAILED')
    def test_original_publisher_return_is_unchanged(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once();h.binding.safe('publication','publish_begin',read_id=rid);token=object();self.assertIs(h.call_publisher(rid,'rgb',lambda:token),token)
        for name in ('depth_processed','aux'):h.call_publisher(rid,name,lambda:None)
        h.binding.safe('publication','publish_complete',read_id=rid);self.assertEqual(self.finish(h)['state'],'MEASUREMENT_CLOSED')
    def test_async_snapshot_identity_maps_to_source(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once()
        h.binding.safe('publication','publish_begin',snapshot=SimpleNamespace(passive_read_id=rid))
        for name in h.publishers:h.call_publisher(rid,name,lambda:None)
        h.binding.safe('publication','publish_complete',snapshot=SimpleNamespace(passive_read_id=rid));self.assertEqual(self.finish(h)['publication_terminals'][rid],'publish_complete')
    def test_duplicate_terminal_refused(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once();h.publish_returned(rid,v);h.binding.safe('publication','publish_complete',read_id=rid)
        self.assertIn('duplicate_publication_terminal',self.finish(h)['failures'])
    def test_terminal_without_begin_is_not_accepted(self):
        h=make_host(self.base(),n=1);rid,v=h.read_once()
        for name in h.publishers:h.call_publisher(rid,name,lambda:None)
        h.binding.safe('publication','publish_complete',read_id=rid);self.assertIn('publication_terminal_without_begin',self.finish(h)['failures'])
