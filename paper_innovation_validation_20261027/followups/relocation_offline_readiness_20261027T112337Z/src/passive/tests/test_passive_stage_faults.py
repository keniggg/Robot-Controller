import copy
from types import SimpleNamespace
from passive_common import PassiveCase, Filter


class StageFaults(PassiveCase):
    def result(self,rt):return rt.completed[next(reversed(rt.completed))]

    def test_wait_error_has_positive_pre_filter_trace_and_cleanup_reset(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);m.pipeline.fail=True
        with self.assertRaisesRegex(IOError,'wait error'):m.read()
        r=self.result(rt)
        self.assertFalse(r['filter_entered']);self.assertFalse(r['history_may_have_updated_before_primary_error'])
        self.assertEqual(r['phase_at_failure'],'wait_for_frames');self.assertTrue(r['cleanup_resets'])

    def test_filter_entered_before_update_error_is_not_called_unfiltered(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);p=Filter(fail_before=True);m.depth_filters=[p]
        with self.assertRaises(ValueError):m.read()
        r=self.result(rt)
        self.assertTrue(r['filter_entered']);self.assertFalse(r['filter_completed'])
        self.assertTrue(r['history_may_have_updated_before_error']);self.assertEqual(p.history_updates,0)

    def test_partial_mutation_then_error_preserved(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);p=Filter(fail=True);m.depth_filters=[p]
        with self.assertRaisesRegex(ValueError,'changed history'):m.read()
        r=self.result(rt)
        self.assertEqual(p.history_updates,1);self.assertEqual(r['outcome'],'read_error')
        self.assertTrue(r['filter_entered']);self.assertTrue(r['history_may_have_updated_before_error'])
        self.assertIsNone(r['filter_processed']);self.assertTrue(r['cleanup_is_not_proof_of_unfiltered_read'])

    def test_clip_failure_after_completed_filter_keeps_true_processed(self):
        rt,m,_=self.runtime_owner();self.start(rt,m)
        def fail(_):raise ValueError('SIMULATED clip exception')
        m._clip_depth_range=fail
        with self.assertRaises(ValueError):m.read()
        r=self.result(rt);self.assertTrue(r['filter_processed']);self.assertEqual(r['phase_at_failure'],'depth_array_and_clip')

    def test_rectification_failure_is_after_filtering(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);m.pair_rectifier.fail=True
        with self.assertRaises(ValueError):m.read()
        r=self.result(rt);self.assertTrue(r['filter_completed']);self.assertEqual(r['phase_at_failure'],'pair_rectification')

    def test_exception_after_complete_diagnostic_does_not_become_success(self):
        rt,m,_=self.runtime_owner();self.start(rt,m)
        def fail(_):raise ValueError('SIMULATED remember failure')
        m._remember_stationary_pair=fail
        with self.assertRaises(ValueError):m.read()
        r=self.result(rt)
        self.assertEqual(r['diagnostic']['result'],'complete');self.assertEqual(r['outcome'],'read_error')
        self.assertTrue(r['filter_completed']);self.assertTrue(r['history_may_have_updated_before_error'])

    def test_cleanup_error_reports_separate_terminal_history_effect(self):
        rt,m,_=self.runtime_owner();self.start(rt,m);m.pipeline.fail=True
        def fail():raise RuntimeError('SIMULATED cleanup error')
        m._visual_stationary.reset=fail
        with self.assertRaisesRegex(RuntimeError,'cleanup'):m.read()
        r=self.result(rt)
        self.assertTrue(r['terminal_error_differs_from_primary'])
        self.assertFalse(r['history_may_have_updated_before_primary_error'])
        self.assertTrue(r['history_may_have_updated_before_error'])

    def test_temporal_warmup_updates_history_without_active_output(self):
        rt,m,_=self.runtime_owner();self.start(rt,m)
        class Visual:
            _anchor=object()
            def observe(self,*args):return dict(qualified=False,reason='warming_up')
            def reset(self):pass
        m._visual_stationary=Visual();temporal=Filter();m.rs.temporal_filter=lambda:temporal
        def fail(_):raise ValueError('SIMULATED after warmup')
        m._clip_depth_range=fail
        with self.assertRaises(ValueError):m.read()
        r=self.result(rt)
        self.assertGreater(temporal.history_updates,0)
        self.assertFalse(r['diagnostic'].get('regional_stationary_evidence',{}).get('active',False))
        self.assertTrue(any(x['name']=='stationary_temporal_process' and x['action']=='complete' for x in r['stages']))
        self.assertTrue(r['history_may_have_updated_before_error'])
