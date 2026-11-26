import copy,json,os,unittest
from pathlib import Path
from bridge_common import make_host,settle
from fixtures_context import context_fixture
from context_from_tape import derive
class ContextIngress(unittest.TestCase):
    def base(self):return Path(os.environ['TEST_OUTPUT'])/self._testMethodName
    def message(self,row):return dict(raw=bytes.fromhex(row['raw_hex']),definition=row['message_definition'],message_type=row['message_type'],md5=row['md5'],publisher=row['publisher'],values=dict(names=row.get('names'),positions=row.get('positions')),connection_header={'latching':'1'})
    def test_raw_context_bytes_and_definitions_saved(self):
        c,e=context_fixture();h=make_host(self.base(),n=1)
        for kind,rows in [('sdk_command',e['sdk_command'][:1]),('accepted_feedback',e['accepted_feedback'][:1]),('tf',e['transforms'][:1]),('tf_static',e['transforms'][-1:])]:
            for row in rows:h.observe_context(kind,self.message(row))
        h.start_driver();r=settle(h)
        for k in ('sdk_command','accepted_feedback','tf','tf_static'):
            self.assertEqual(r['context_counts'][k],1);self.assertTrue(list((Path(h.permit.output)/'payload').rglob(k+'.rosmsg')))
    def test_research_clock_budget_unknown_does_not_gate_recording(self):
        h=make_host(self.base(),n=1);h.start_driver();r=settle(h);self.assertEqual(r['state'],'MEASUREMENT_CLOSED');self.assertEqual(r['context_window_status'],'requires_postflight')
    def test_changed_continuous_command_is_recorded_and_faulted(self):
        c,e=context_fixture();h=make_host(self.base(),n=1);row=e['sdk_command'][0];h.observe_context('sdk_command',self.message(row));row=copy.deepcopy(row);row['positions'][0]=.1;h.observe_context('sdk_command',self.message(row));h.finish_owner_interval(readback=False);r=settle(h);self.assertIn('continuous_command_changed',r['failures'])
    def test_bad_callback_isolated_from_owner(self):
        h=make_host(self.base(),n=1);h.observe_context('tf',{'raw':b'x'});rid,value=h.read_once();self.assertIs(value,h.binding.owner.returned);h.finish_owner_interval(readback=False);self.assertEqual(settle(h)['state'],'FAILED')
    def test_boundary_readback_not_per_frame(self):
        h=make_host(self.base(),n=2);h.start_driver();settle(h);self.assertEqual(h.binding.owner.mode_depth_preset.advanced.reads,2)
        tape=[json.loads(s) for s in (Path(h.permit.output)/'payload/events.jsonl').read_text().splitlines()]
        self.assertEqual([x['boundary'] for x in tape if x['event']=='advanced_readback'],['start','end'])
    def test_no_new_gate_or_parameter_query_in_context_callback(self):
        c,e=context_fixture();h=make_host(self.base(),n=1);h.observe_context('tf',self.message(e['transforms'][0]));self.assertEqual(h.binding.owner.provider_calls,0);self.assertEqual(h.binding.owner.mode_depth_preset.advanced.reads,0);h.start_driver();settle(h)
