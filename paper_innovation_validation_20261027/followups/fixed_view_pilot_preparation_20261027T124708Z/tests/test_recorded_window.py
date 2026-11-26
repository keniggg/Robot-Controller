import unittest
from fixtures_context import context_fixture
from recorded_window import check_recorded_window
class Window(unittest.TestCase):
    def setUp(self):
        self.c,self.e=context_fixture()
        self.events=[dict(event=k,read_id='r',monotonic_sec=t,clock_domain=self.c['monotonic_clock'],clock_epoch=self.e['clock_epoch']) for k,t in [('source_begin',1.),('source_stage',1.02),('source_stage',1.04),('source_end',1.1),('source_complete_pair',1.12)]]
        self.events[0]['owner']={'camera_owner_id':self.e['owner_id']};self.events[1].update(name='filter',action='enter');self.events[2].update(name='filter',action='error')
    def test_every_stage_included_without_trusting_user_time_subset(self):
        self.e['required_times']=[1.]
        r=check_recorded_window(self.c,self.e,self.events);self.assertEqual(r['status'],'pass',r);self.assertIn(1.02,r['required_times']);self.assertIn(1.12,r['required_times'])
    def test_source_context_clock_binding_missing(self):
        del self.events[1]['clock_domain'];self.assertEqual(check_recorded_window(self.c,self.e,self.events)['status'],'unknown')
    def test_source_owner_differs(self):
        self.events[0]['owner']['camera_owner_id']='other';self.assertEqual(check_recorded_window(self.c,self.e,self.events)['status'],'fail')
    def test_inflight_no_sealed_success(self):
        self.events=self.events[:2];self.assertNotEqual(check_recorded_window(self.c,self.e,self.events)['status'],'pass')
    def test_duplicate_read_terminal_rejected(self):
        self.events.insert(-1,dict(self.events[-2]));self.assertEqual(check_recorded_window(self.c,self.e,self.events)['status'],'fail')
    def test_end_after_context_window(self):
        self.events[-1]['monotonic_sec']=1.5;self.assertNotEqual(check_recorded_window(self.c,self.e,self.events)['status'],'pass')
