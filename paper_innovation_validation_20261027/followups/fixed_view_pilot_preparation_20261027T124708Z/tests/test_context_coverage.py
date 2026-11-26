import unittest
from fixtures_context import context_fixture,sync_wire
from context_checks import check_context
class ContextCoverage(unittest.TestCase):
    def setUp(self):self.c,self.e=context_fixture()
    def check(self,code,status='fail'):
        r=check_context(self.c,self.e);self.assertEqual(r['status'],status,r);self.assertTrue(any(code in i['code'] for i in r['issues']),r)
    def test_empty_context(self):self.e['window']=None;self.check('window_missing','unknown')
    def test_end_uncovered(self):self.e['sdk_command']=self.e['sdk_command'][:-2];self.check('window_not_bracketed')
    def test_interior_gap(self):self.e['accepted_feedback']=[self.e['accepted_feedback'][0],self.e['accepted_feedback'][-1]];self.check('coverage_gap')
    def test_out_of_order(self):self.e['sdk_command'][1:3]=reversed(self.e['sdk_command'][1:3]);self.check('out_of_order')
    def test_age_stale(self):self.c['policies']['sdk_command_max_age_sec']['value']=.01;self.e['required_times'].append(1.05);self.check('stale_or_unavailable')
    def test_arrival_late(self):self.e['sdk_command'][1]['arrival_monotonic']=1.19;self.check('timestamp_reorder')
    def test_no_clock_map(self):self.e['clock_maps']=[];self.check('clock_map_missing','unknown')
    def test_ambiguous_clock_map(self):self.e['clock_maps']*=2;self.check('clock_map_missing_or_ambiguous','unknown')
    def test_uncertain_clock(self):self.e['clock_maps'][0]['uncertainty_sec']=.01;self.check('clock_uncertainty_exceeded')
    def test_epoch_jump(self):self.e['sdk_command'][2]['clock_epoch']='second';self.check('clock_epoch_changed')
    def test_future_stamp(self):self.e['clock_maps'][0]['offset']=.5;self.check('message_from_future')
    def test_expired_mapping(self):self.e['clock_maps'][0]['valid_source_interval']=[0.,1.];self.check('clock_map_outside_validity')
    def test_pending_budget(self):self.c['policies']['tf_max_age_sec']['value']=None;self.check('policy_pending','unknown')
    def test_synthetic_budget_cannot_be_promoted(self):self.e['source_kind']='live_observer';self.check('synthetic_policy_used_as_real')
    def test_wrong_joint_order(self):self.e['accepted_feedback'][0]['names'].reverse();sync_wire(self.e['accepted_feedback'][0],'accepted_feedback');self.check('joint_content_invalid')
    def test_wrong_feedback_units(self):self.e['accepted_feedback'][0]['units']=['deg','deg'];self.check('joint_content_invalid')
    def test_distinct_feedback_and_command_joint_sets(self):
        self.assertNotEqual(self.c['joint_contracts']['accepted_feedback']['names'],self.c['joint_contracts']['sdk_command']['names'])
        self.assertEqual(check_context(self.c,self.e)['status'],'pass')
    def test_wrong_transmitted_measured_header(self):
        self.e['accepted_feedback'][0]['header_frame_id']='SIM_transmitted';sync_wire(self.e['accepted_feedback'][0],'accepted_feedback');self.check('wire_content_invalid')
    def test_feedback_has_no_command_identity(self):self.e['accepted_feedback'][0]['command_id']='unseen';self.check('feedback_not_bound_to_command')
    def test_command_changes(self):self.e['sdk_command'][2]['positions']=[.1,0.];sync_wire(self.e['sdk_command'][2],'sdk_command');self.check('continuous_command_changed')
    def test_control_owner_changed(self):self.e['sdk_command'][0]['control_owner_id']='other';self.check('control_owner_missing_or_changed')
    def test_gate_false(self):self.e['stationary_gate'][1]['value']=False;self.check('original_gate_unqualified')
    def test_gate_cache_rule_preserved(self):self.e['stationary_gate']=[dict(self.e['stationary_gate'][0],observed_monotonic=.5)];self.check('original_gate_cache_stale')
    def test_missing_feedback_acceptance_unknown(self):self.e['accepted_feedback'][0]['accepted']=None;self.check('feedback_acceptance_unknown','unknown')
    def test_observer_sequence_not_source_loss(self):
        self.e['sdk_command'][3]['observer_seq']=30;self.e['sdk_command'][4]['observer_seq']=31
        self.assertEqual(check_context(self.c,self.e)['status'],'pass')
