import copy,unittest
from fixtures_context import context_fixture,sync_wire
from context_checks import check_context
class TFContent(unittest.TestCase):
    def setUp(self):self.c,self.e=context_fixture()
    def check(self,code,status='fail'):
        r=check_context(self.c,self.e);self.assertEqual(r['status'],status,r);self.assertTrue(any(code in i['code'] for i in r['issues']),r)
    def test_complete_synthetic_chain(self):self.assertEqual(check_context(self.c,self.e)['status'],'pass')
    def test_missing_actual_roles(self):self.c['roles']['tcp']=None;self.check('required_frame_roles_pending','unknown')
    def test_disconnected_chain(self):self.c['tf_edges'][0]['parent']='unrelated';self.check('disconnected')
    def test_cycle(self):self.c['tf_edges'][0]['parent']='SIM_mount';self.check('tf_cycle')
    def test_multiple_parents(self):self.c['tf_edges'].append(dict(self.c['tf_edges'][1],id='second'));self.check('multiple_tf_parents')
    def test_missing_edge(self):self.e['transforms']=[x for x in self.e['transforms'] if x['edge_id']!='depth'];self.check('tf_edge_missing','unknown')
    def test_wrong_direction(self):self.e['transforms'][0]['parent']='wrong';sync_wire(self.e['transforms'][0],'tf');self.check('tf_direction_unit_or_version')
    def test_wrong_unit(self):self.e['transforms'][0]['unit']='mm';self.check('tf_direction_unit_or_version')
    def test_zero_quaternion(self):self.e['transforms'][0]['quaternion_xyzw']=[0.,0.,0.,0.];sync_wire(self.e['transforms'][0],'tf');self.check('invalid_transform_content')
    def test_nonnormalized_quaternion(self):self.e['transforms'][0]['quaternion_xyzw']=[0.,0.,0.,2.];sync_wire(self.e['transforms'][0],'tf');self.check('quaternion_not_unit')
    def test_nonfinite_transform(self):self.e['transforms'][0]['translation_m'][0]=float('nan');self.check('invalid_transform_content')
    def test_unknown_tolerance_is_not_defaulted(self):self.c['policies']['quaternion_norm_tolerance']['value']=None;self.check('policy_pending','unknown')
    def test_wrong_publisher(self):self.e['transforms'][0]['publisher']='other';self.check('wrong_owner_or_publisher')
    def test_static_change(self):
        row=copy.deepcopy(self.e['transforms'][-1]);row['translation_m'][0]=1.;sync_wire(row,'tf_static');self.e['transforms'].append(row);self.check('static_transform_changed')
    def test_static_latch_unknown(self):self.e['transforms'][-1]['latched']=None;self.check('static_latch_or_start_unknown','unknown')
    def test_static_validity_unknown(self):self.e['transforms'][-1]['valid_interval']=None;self.check('static_validity_missing','unknown')
    def test_raw_sha_mismatch(self):self.e['transforms'][0]['raw_sha256']='0'*64;self.check('message_raw_sha_mismatch')
    def test_detached_content_not_matching_raw(self):self.e['transforms'][0]['translation_m'][0]=.1;self.check('wire_content_invalid')
    def test_truncated_wire(self):
        row=self.e['transforms'][0];row['raw_hex']=row['raw_hex'][:-2];self.check('wire_content_invalid')
    def test_schema_binding_wrong(self):self.e['transforms'][0]['md5']='different';self.check('message_schema_mismatch')
