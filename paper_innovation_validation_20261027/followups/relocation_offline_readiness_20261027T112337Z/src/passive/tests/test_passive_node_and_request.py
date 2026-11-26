import contextlib
import io
import json
import threading
import time
from types import SimpleNamespace
from passive_common import PassiveCase, Message, camera_class
from request_fixed_view_once import main, build_request


class NodeAndRequest(PassiveCase):
    def node(self):
        self.stamp=SimpleNamespace(to_nsec=lambda:1792807897584093093)
        ros=SimpleNamespace(is_shutdown=lambda:False,Time=SimpleNamespace(now=lambda:self.stamp),logwarn_throttle=lambda *a:None)
        cls=camera_class(ros);node=object.__new__(cls)
        node._shutdown_requested=False;node._camera_started=True;node._runtime_geometry_ready=True
        node._async_publication_enabled=True;node._recent_read_lock=threading.RLock();node._recent_read_generation=0
        node._diagnostic_clock=time.monotonic;node._monotonic=time.monotonic
        node._timed_stage=lambda timings,name,fn:fn();node._sync_depth_preset=lambda **kw:None
        node._remember_successful_read=lambda *a,**kw:None;node._upstream_requested=lambda:False
        node._report_slow_cycle=lambda *a:None;node._pace_simulated_camera=lambda:setattr(node,'_shutdown_requested',True)
        node._upstream_for_publication=lambda cam:None
        return node

    def test_actual_spin_records_source_before_not_due_disposition(self):
        node=self.node();rt,m,_=self.runtime_owner();self.start(rt,m,n=2)
        node.cam=m;node.cfg=rt.camera_config;node._passive_observer=rt;node._publication_is_due=lambda:False
        node.spin()
        names=[e['event'] for e in rt.sink.events]
        self.assertLess(names.index('source_complete_pair'),names.index('publication_not_due'))
        self.assertEqual(rt.journal.counts['source_complete'],1);self.assertEqual(rt.journal.counts['publication_dropped'],1)

    def test_actual_spin_hands_independent_read_id_to_existing_worker(self):
        node=self.node();rt,m,_=self.runtime_owner();self.start(rt,m,n=2);received=[]
        node.cam=m;node.cfg=rt.camera_config;node._passive_observer=rt;node._publication_is_due=lambda:True
        node._publication_worker=SimpleNamespace(submit=lambda *a,**kw:received.append(kw) or True)
        node.spin()
        self.assertEqual(received,[{'passive_read_id':m._passive_read_id}]);self.assertTrue(m.capture_upstream_enabled)

    def test_publish_API_failure_keeps_component_event_and_original_error(self):
        node=self.node();rt,m,_=self.runtime_owner();self.start(rt,m,n=2);self.complete_read(rt,m,stamp=self.stamp.to_nsec())
        node._passive_observer=rt;node.frame_id='SIMULATED_camera'
        node.bridge=SimpleNamespace(cv2_to_imgmsg=lambda *a,**kw:SimpleNamespace(header=SimpleNamespace()))
        error=IOError('SIMULATED publish failure')
        def fail(msg):raise error
        node.pub_color=SimpleNamespace(publish=fail);node.pub_depth=SimpleNamespace()
        with self.assertRaises(IOError) as caught:node.publish_image(node.pub_color,None,'bgr8',self.stamp)
        self.assertIs(caught.exception,error)
        self.assertEqual(rt.journal.counts['publication_rgb_error'],1)
        self.assertEqual(rt.journal.counts['source_errors'],0)

    def test_pending_plan_exits_without_creating_control_or_scene(self):
        before=list(self.root.iterdir())
        with contextlib.redirect_stderr(io.StringIO()):result=main(['--control-directory',str(self.root/'absent'),'--session-name','SIMULATED'])
        self.assertEqual(result,78);self.assertEqual(list(self.root.iterdir()),before)

    def test_request_rejects_stale_status_simulation_and_unsafe_name(self):
        plan=dict(confirmation='confirmed',source_read_attempts=2,max_duration_sec=1,fixed_view_only=True)
        status=dict(schema='passive_owner_status_v2',enabled=True,source_kind='synthetic_fixture',recording_active=False,
            stationary_gate=True,status_monotonic_sec=time.monotonic(),owner={'camera_owner_id':'SIMULATED','simulated':False})
        with self.assertRaisesRegex(ValueError,'simulation'):build_request(plan,status,'new')
        with self.assertRaisesRegex(ValueError,'safe'):build_request(plan,status,'../old',allow_simulated=True)
        status['source_kind']='live_observer';status['status_monotonic_sec']-=10
        with self.assertRaisesRegex(ValueError,'stale'):build_request(plan,status,'new')

    def test_recording_stop_ticket_only_closes_recorder(self):
        rt,m,_=self.runtime_owner();rt.control.mkdir();self.start(rt,m,n=3,request_id='SIMULATED')
        (rt.control/'stop_SIMULATED.json').write_text('{}')
        self.finish(rt,m);self.assertEqual(rt.stop_reason,'client_requested_recording_stop')
        self.assertIsNotNone(m.pipeline);self.assertEqual(m.pipeline.index,0)

    def test_lifecycle_boundary_does_not_query_or_change_device(self):
        rt,m,_=self.runtime_owner();self.start(rt,m,n=3)
        rt.owner_boundary(m,'SIMULATED_lifecycle_boundary');rt.finalizer.join(2)
        self.assertFalse(rt.active);self.assertEqual(m.mode_depth_preset.advanced.calls,1)
        self.assertEqual(m.pipeline.index,0);self.assertIn('lifecycle',rt.final_result['reason'])
