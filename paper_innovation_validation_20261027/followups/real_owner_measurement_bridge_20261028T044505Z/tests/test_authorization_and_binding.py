import copy,json,os,time,unittest
from pathlib import Path
from bridge_common import FixtureOwner,make_host,settle
from bridge_contract import Limits,check_plan,authorize_live,ROOT,offline_test_permit
from owner_binding import OwnerBinding
class Authorization(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def test_real_defaults_off_but_not_permanent_false(self):
        c=json.loads((ROOT/'config/live.defaults.json').read_text());r=check_plan(c)
        self.assertFalse(r['real_enabled']);self.assertTrue(r['measurement_can_start_after_authorization_and_binding']);self.assertTrue(r['structurally_valid'])
    def test_switch_alone_not_authorization(self):
        with self.assertRaises(PermissionError):authorize_live({'enabled':True},{})
    def test_no_confirmation_in_defaults(self):
        c=json.loads((ROOT/'config/live.defaults.json').read_text());self.assertEqual(c['proposal']['status'],'pending');self.assertEqual(c['thirty_plus_150_status'],'pending')
    def test_unknown_research_budgets_do_not_block_measurement(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h);self.assertEqual(r['state'],'MEASUREMENT_CLOSED',r)
    def test_formal_owner_scope_rejected(self):
        with self.assertRaises(ValueError):OwnerBinding(FixtureOwner(),{},'production','x','synthetic_fixture')
    def test_synthetic_owner_cannot_be_real(self):
        with self.assertRaises(ValueError):OwnerBinding(FixtureOwner(),{},'independent_research_owner','x','live_observer')
    def test_bridge_will_not_enable_upstream(self):
        o=FixtureOwner();o.capture_upstream_enabled=False
        with self.assertRaises(ValueError):OwnerBinding(o,{},'independent_research_owner','x','synthetic_fixture')
        self.assertFalse(o.capture_upstream_enabled)
    def test_wrong_code_sha_rejected(self):
        from dataclasses import replace
        o=FixtureOwner();b=self.base();b.mkdir();bind=OwnerBinding(o,{},'independent_research_owner','x','synthetic_fixture');p=offline_test_permit(bind.identity['camera_owner_id'],{},b/'output',Limits(1,1,.2,1))
        with self.assertRaises(ValueError):replace(p,source_sha256='0'*64).verify()
    def test_finite_resource_limits_required(self):
        for lim in [Limits(0,1,1,1),Limits(1,1,None,1),Limits(1,1,1,float('inf'))]:
            with self.assertRaises(ValueError):lim.check()
    def test_device_start_and_queries_never_called(self):
        o=FixtureOwner();o.start=lambda: (_ for _ in ()).throw(AssertionError('start forbidden'));o.stop=o.start;o.get_option=o.start
        h=make_host(self.base(),owner=o,n=1);h.start_driver();r=settle(h);self.assertEqual(r['state'],'MEASUREMENT_CLOSED')
