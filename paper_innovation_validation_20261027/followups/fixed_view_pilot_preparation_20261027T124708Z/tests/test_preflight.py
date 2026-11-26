import copy,json,unittest
from pathlib import Path
from fixtures_context import context_fixture,identity_fixture
from preflight import validate,prepare_attachment
from research_paths import ROOT,checked_output,frozen_source
class Preflight(unittest.TestCase):
    def setUp(self):
        self.p=json.loads((ROOT/'config/pilot.pending.json').read_text());self.c,self.ctx=context_fixture()
        self.e=dict(source_kind='synthetic_fixture',identity=identity_fixture(),context=self.ctx)
    def codes(self):return [x['code'] for x in validate(self.p,self.c,self.e)['issues']]
    def test_positive_fixture_never_authorizes_real(self):
        r=validate(self.p,self.c,self.e);self.assertEqual(r['context']['status'],'pass');self.assertFalse(r['ready_to_capture']);self.assertFalse(r['real_entry_enabled']);self.assertEqual(r['thirty_plus_150_status'],'pending')
    def test_actual_missing_is_unknown(self):
        r=validate(self.p,json.loads((ROOT/'config/context_contract.pending.json').read_text()),json.loads((ROOT/'config/real_evidence.UNKNOWN.json').read_text()))
        self.assertEqual(r['preparation_contract_status'],'blocked');self.assertTrue(any('actual_identity_missing' in x['code'] for x in r['issues']))
    def test_real_flag_cannot_enable(self):self.p['real_enabled']=True;self.assertIn('real_switch_must_stay_off',self.codes())
    def test_no_auto_confirm(self):self.p['confirmation']='confirmed';self.assertIn('this_preparation_is_not_capture_authorization',self.codes())
    def test_30_150_pending(self):self.p['thirty_plus_150_status']='confirmed';self.assertIn('30_plus_150_must_remain_pending',self.codes())
    def test_advanced_wrong_sha(self):self.e['identity']['advanced_readback']['sha256']='0'*64;self.assertIn('identity_sha_mismatch:advanced_readback',self.codes())
    def test_boundary_not_per_frame(self):self.e['identity']['advanced_readback']['scope']='per_frame';self.assertIn('advanced_scope_or_parameters',self.codes())
    def test_no_device_unit_default(self):self.e['identity']['actual_profile']['depth_scale_m_per_unit']=None;self.assertIn('native_depth_unit_invalid',self.codes())
    def test_disk_version_not_loaded_version(self):self.e['identity']['loaded_sources'][0]['loaded_code_identity']=None;self.assertIn('loaded_version_binding_unknown',self.codes())
    def test_formal_owner_forbidden(self):self.e['identity']['loaded_sources'][0]['scope']='production';self.assertIn('production_owner_forbidden',self.codes())
    def test_output_escape(self):self.p['future_output']='/tmp/forbidden';self.assertIn('output_boundary',self.codes())
    def test_no_implicit_preset_change(self):self.e['identity']['actual_profile']['mode_depth_preset']['preset']='other';self.assertIn('target_profile_mismatch_no_switch',self.codes())
    def test_attachment_is_non_executable_spec(self):
        x=prepare_attachment(self.p,self.c,self.e);self.assertFalse(x['ready']);self.assertIn('send_brake',x['prohibited_capabilities'])
    def test_reused_helper_identities(self):
        for k in ('collector_legacy','upstream_depth','geometry_bitmap'):self.assertTrue(ROOT in frozen_source(k).parents)
    def test_old_path_output_refused(self):
        with self.assertRaises(ValueError):checked_output(ROOT.parent/'relocation_offline_readiness_20261027T112337Z/runs/forbidden')
