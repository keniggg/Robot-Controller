from types import SimpleNamespace
import numpy as np
from passive_common import PassiveCase, Filter, Frame, regional


class RegionalFaults(PassiveCase):
    def setup_region(self,factory):
        rt,m,e=self.runtime_owner();self.start(rt,m,n=3);read=rt.begin_read(m)
        r=regional.RegionalStationaryDepth(factory);r._geometry((3,4))
        class Qualified:
            def __init__(self):self._anchor=object()
            def observe(self,*a):return dict(qualified=True,reason='SIMULATED_qualified')
            def reset(self):self._anchor=None
        for row in r._regions:row['visual']=Qualified()
        r._passive_observer=rt;r._passive_read_id=read
        k=e['upstream_metadata']['profile']['native_depth_intrinsics']
        frame=Frame(e['arrays']['depth_native'].copy(),k,'depth')
        source=dict(frame_number=1,device_timestamp_ms=1000.,timestamp_domain='hardware_clock',stream_fps=15.)
        return rt,m,r,read,frame,e['arrays']['color_native'],source

    def test_partial_regional_history_error_then_reset_keeps_stage(self):
        f=Filter(fail=True)
        rt,m,r,read,frame,color,source=self.setup_region(lambda **kw:f)
        with self.assertRaisesRegex(ValueError,'changed history') as caught:
            r.process(frame,color,source,1.,True,aligned_to_color=True)
        result=rt.journal.finish(read,{},caught.exception,rt.camera_owner(m))
        self.assertEqual(f.history_updates,1);self.assertTrue(result['filter_entered'])
        self.assertTrue(result['history_may_have_updated_before_error'])
        self.assertTrue(all(x['filter'] is None for x in r._regions))
        self.assertTrue(any(e['event']=='regional_history_reset' for e in rt.sink.events))

    def test_current_zero_hole_rejection_remains_and_stage_completed(self):
        class Fill(Filter):
            def process(self,frame):
                super().process(frame);z=frame.array.copy();z[z==0]=999
                return Frame(z,frame.profile.k,'depth')
        rt,m,r,read,frame,color,source=self.setup_region(lambda **kw:Fill())
        frame.array[0,0]=0
        with self.assertRaisesRegex(ValueError,'filled_current_depth_holes') as caught:
            r.process(frame,color,source,1.,True,aligned_to_color=True)
        result=rt.journal.finish(read,{},caught.exception,rt.camera_owner(m))
        self.assertTrue(result['filter_completed']);self.assertTrue(result['history_may_have_updated_before_error'])
        self.assertEqual(frame.array[0,0],0)

    def test_success_retains_distinct_filter_instances_and_constants(self):
        made=[]
        def factory(**kw):
            made.append((Filter(),kw));return made[-1][0]
        rt,m,r,read,frame,color,source=self.setup_region(factory)
        out,report=r.process(frame,color,source,1.,True,aligned_to_color=True)
        self.assertEqual(len(made),5);self.assertEqual(len({id(x[0]) for x in made}),5)
        self.assertTrue(all(kw==dict(alpha=.4,delta=100,persistence=0) for _,kw in made))
        self.assertTrue(report['fully_active']);np.testing.assert_array_equal(out,frame.array)

    def test_unqualified_encoder_keeps_original_rejection_and_no_filter(self):
        made=[]
        rt,m,r,read,frame,color,source=self.setup_region(lambda **kw:made.append(kw))
        out,report=r.process(frame,color,source,1.,False,aligned_to_color=True)
        self.assertFalse(made);self.assertEqual(report['reason'],'encoder_or_mode_inactive')
        self.assertFalse(rt.journal.reads[read]['filter_entered'])
        np.testing.assert_array_equal(out,frame.array)
