import unittest
from fixtures_context import context_fixture
from context_adapter import rows_from_callback,required_times_from_source_events
class Adapter(unittest.TestCase):
    def setUp(self):
        self.c,self.e=context_fixture();self.row=self.e['sdk_command'][0]
        self.bind=dict(camera_owner_id='SIMULATED_owner',control_owner_id='SIM_control',clock_epoch='SIM_clock_epoch',clock_domain='SIM_ROS',joint_units=['rad','rad'],translation_unit='m',tf_versions={'robot':'SIM_v1'})
    def event(self,row):return dict(message_type=row['message_type'],md5=row['md5'],publisher=row['publisher'],received_monotonic=row['arrival_monotonic'],sequence=row['observer_seq'],command_id=row.get('command_id'))
    def test_joint_decodes_actual_supplied_bytes(self):
        r=self.row;rows=rows_from_callback('sdk_command',bytes.fromhex(r['raw_hex']),r['message_definition'],self.event(r),self.bind,self.c)
        self.assertEqual(rows[0]['names'],r['names']);self.assertEqual(rows[0]['positions'],r['positions']);self.assertEqual(rows[0]['header_stamp_ns'],r['header_stamp_ns']);self.assertIsNone(rows[0]['source_sequence'])
    def test_tf_content_direction_retained(self):
        r=self.e['transforms'][0];rows=rows_from_callback('tf',bytes.fromhex(r['raw_hex']),r['message_definition'],self.event(r),self.bind,self.c)
        self.assertEqual(rows[0]['parent'],r['parent']);self.assertEqual(rows[0]['edge_id'],'robot')
    def test_unknown_binding_not_guessed(self):
        r=self.row;del self.bind['control_owner_id']
        with self.assertRaises(ValueError):rows_from_callback('sdk_command',bytes.fromhex(r['raw_hex']),r['message_definition'],self.event(r),self.bind,self.c)
    def test_unregistered_transform_not_silently_accepted(self):
        r=self.e['transforms'][0];self.c['tf_edges']=[]
        with self.assertRaises(ValueError):rows_from_callback('tf',bytes.fromhex(r['raw_hex']),r['message_definition'],self.event(r),self.bind,self.c)
    def test_times_derived_from_every_source_stage(self):
        es=[dict(event=k,read_id='r',monotonic_sec=t) for k,t in [('source_begin',1),('source_stage',1.03),('source_stage',1.06),('source_end',1.1),('source_complete_pair',1.11)]]
        self.assertEqual(required_times_from_source_events(es,dict(start=1,end=1.2)),[1,1.03,1.06,1.1,1.11,1.2])
    def test_missing_source_time_blocks(self):
        with self.assertRaises(ValueError):required_times_from_source_events([dict(event='source_begin',read_id='r')],dict(start=1,end=2))
