import copy,json,os,unittest
from pathlib import Path
from bridge_common import FixtureOwner,make_host,settle
from owner_binding import OwnerBinding
class SameRead(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def finish(self,h):h.finish_owner_interval(readback=False);return settle(h)
    def test_six_planes_separately_saved(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h);self.assertEqual(r['same_read_pairs'],1)
        for n in ('color_native','depth_native','depth_aligned_unfiltered','depth_rectified_unfiltered','rgb','depth_processed'):self.assertTrue(list((Path(h.permit.output)/'payload').rglob(n+'.npy')))
    def test_native_identity_mismatch_refuses_pair(self):
        h=make_host(self.base(),n=1);original=h.bridge.raw_frames
        def altered(rid,frames,ids):
            original(rid,frames,ids);h.bridge.native[rid]['ids']['depth']['frame_number']+=1
        h.bridge.raw_frames=altered;rid,v=h.read_once();h.publish_returned(rid,v);r=self.finish(h);self.assertEqual(r['state'],'FAILED');self.assertEqual(r['same_read_pairs'],0)
    def test_native_hash_mismatch_refuses_pair(self):
        h=make_host(self.base(),n=1);original=h.bridge.raw_frames
        def altered(rid,frames,ids):original(rid,frames,ids);h.bridge.native[rid]['hashes']['depth_native']='0'*64
        h.bridge.raw_frames=altered;rid,v=h.read_once();h.publish_returned(rid,v);self.assertEqual(self.finish(h)['same_read_pairs'],0)
    def test_pipeline_change_vetoes_new_admission(self):
        h=make_host(self.base(),n=1);h.binding.owner.pipeline=object();rid,v=h.read_once();self.assertIsNone(rid);self.assertEqual(self.finish(h)['state'],'FAILED')
    def test_binding_does_not_reset_history(self):
        o=FixtureOwner();h=make_host(self.base(),owner=o,n=1);self.assertEqual(o._stationary_history_epoch,3);h.start_driver();settle(h);self.assertEqual(o._stationary_history_epoch,3)
    def test_owner_hooks_restored_after_normal_end(self):
        o=FixtureOwner();before=set(o.__dict__);h=make_host(self.base(),owner=o,n=1);h.start_driver();settle(h)
        for key in ('_read_stage','_raw_frame_diagnostics','_reset_stationary_history','_passive_encoder_evidence'):self.assertEqual(key in o.__dict__,key in before)
    def test_same_pipeline_cannot_have_two_bridges(self):
        h=make_host(self.base(),n=1);b=OwnerBinding(h.binding.owner,h.binding.configuration,'independent_research_owner','second','synthetic_fixture')
        with self.assertRaises(ValueError):b.install(h.bridge)
        h.start_driver();settle(h)
