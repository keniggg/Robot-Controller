import unittest
from measurements import summarize,statistics
class Measurements(unittest.TestCase):
    def test_read_wall_includes_wait_not_pure_compute(self):
        e=[dict(event='source_begin',read_id='a',monotonic_sec=1),dict(event='source_end',read_id='a',monotonic_sec=2)]
        r=summarize(e,{'source':{'source_started':1}},'synthetic_fixture');self.assertEqual(r['read_wall_sec']['max'],1);self.assertIsNone(r['sensor_internal_acquisition_count'])
    def test_number_jump_is_not_loss_count(self):
        e=[dict(event='source_native_input',device_frames={'depth':dict(frame_number=n,timestamp_domain='SIM')}) for n in [2,5]]
        r=summarize(e,{},'synthetic_fixture');self.assertEqual(len(r['sdk_number_discontinuities']),1);self.assertIsNone(r['transport_loss_without_source_sequence'])
    def test_enter_without_end_is_unknown(self):
        r=summarize([dict(event='source_stage',read_id='x',name='filter',action='enter',monotonic_sec=1)],{},'synthetic_fixture');self.assertEqual(r['unknown'][0]['reason'],'stage_enter_without_terminal')
    def test_failure_terminal_can_measure_duration(self):
        e=[dict(event='source_stage',read_id='x',name='filter',action=a,monotonic_sec=t) for a,t in [('enter',1),('error',1.1)]]
        self.assertAlmostEqual(summarize(e,{},'synthetic_fixture')['phase_wall_sec']['filter']['max'],.1)
    def test_unknown_time_not_zero(self):
        r=summarize([dict(event='source_begin',read_id='x')],{},'synthetic_fixture');self.assertIsNone(r['read_wall_sec']['max'])
    def test_four_count_domains_retained(self):
        x={k:{'count':i} for i,k in enumerate(('source','publication','observer','writer'))};r=summarize([],x,'synthetic_fixture')
        for k,v in x.items():self.assertEqual(r['layered_counts'][k],v)
