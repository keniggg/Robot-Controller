"""Directed software-only tests for the vision lifecycle. No MuJoCo, model, or exposure."""
import importlib.util
import json
import os
from pathlib import Path
import statistics
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


SOURCE = Path(__file__).with_name('observation_pilot_vision.py')
if not SOURCE.is_file():
    SOURCE = Path(__file__).resolve().parents[1]/'source/worktree/simulation_validation/observation_pilot_vision.py'
spec = importlib.util.spec_from_file_location('vision_phase_test',SOURCE)
vision = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vision)


def decode_rows(path):
    return [json.loads(x) for x in path.read_text().splitlines()]


class NeverMask:
    def any(self):
        return False


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='vision_lifecycle_units_')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.session = v = vision.ObservationVision.__new__(vision.ObservationVision)
        v.base, v.run_id, v.model = self.root, 'local_software_test', object()
        v.formal_out = self.root/'vision'
        v.preflight_out = self.root/'vision_preflight'
        v.camera = SimpleNamespace(cam_id=0, near_scope={},close=Mock())
        v.cam_name = 'unknown_rgbd'
        v.np = SimpleNamespace(median=statistics.median)
        v.cfg = {'camera_fps':15,'physics_step_us':2000,'detection_stride_regular_frames':3,
                 'model_sha256':'testing_fixture','dependencies':{'renderer':{}},'render_group_ids':{},
                 'delivery_policy':'TESTING ONLY','tactile_interface':'NOT_CONNECTED'}
        v.put_array = lambda p, value: p.write_bytes(bytes(value))
        v._sample = Mock(return_value=(b'rgb',b'depth',b'full',{}, {},112233))
        v._persist_sample = self.persist
        v.support = b'support'
        v.warmup_result = None
        v.preflight_completed = v.run_started = v.closed = False
        v.gl_renderer = 'TEST_ONLY'
        v.startup_wall_ns = v.renderer_init_ns = 0
        v.c = self.make_consumer()
        v.resource_identity = dict(process_pid=os.getpid(),detector_id=id(v.c.detector),
                                   renderer_id=id(v.camera),model_id=id(v.model))
        v._open_sequence(v.preflight_out,'PREFLIGHT',-1)
        self.addCleanup(self.close_if_open)

    def close_if_open(self):
        if not self.session.closed:
            self.session.close()

    def persist(self,rgb,depth,full,rgb_path,depth_path,state_path):
        rgb_path.write_bytes(rgb)
        depth_path.write_bytes(depth)
        state_path.write_bytes(full)
        return b'bgr'

    def make_consumer(self):
        c = vision.InferenceConsumer.__new__(vision.InferenceConsumer)
        c.detector = SimpleNamespace(provenance={})
        c.detector_dependency_import_ns = c.model_load_ns = 0
        c.track_config = {}
        c.gate_config = {}
        c.tracker_type = lambda cfg: SimpleNamespace(last_detector=None,state={'V1':None,'V2':None},
                                                     last_evidence={'V0':None,'V1':None,'V2':None})
        def gate(cfg):
            return SimpleNamespace(by_method={
                k: SimpleNamespace(pending=False,seen_edges=set(),previous_meta=None)
                for k in ('V1','V2')})
        c.gate_type = gate
        def infer(path,depth,support,intrinsics,scheduled):
            import time
            hdr = dict(status='no_detection' if scheduled else 'not_scheduled',
                       accepted_detector_anchor=False,error=None,exception_chain=None)
            if scheduled:
                hdr.update(inference_started_ns=time.monotonic_ns(),inference_complete_ns=time.monotonic_ns())
            return hdr,None
        c.infer = Mock(side_effect=infer)
        def consume(packet):
            f=packet['frame']
            if f['frame_id'] != c.last_received_frame+1:
                raise AssertionError('baseline consumer requires sequential IDs')
            c.last_received_frame=f['frame_id']
            for ep in c.gate.by_method.values():
                ep.pending=True
                ep.seen_edges.add('right')
                ep.previous_meta = f
            c.tracker.last_evidence['V1'] = f
            return {k: ({'method':k,'q1_state':'REJECTED','tracker_valid':False},None,None,NeverMask())
                    for k in ('V1','V2')}
        c.consume = Mock(side_effect=consume)
        return c

    def set_sample_completed_now(self):
        import time
        self.session._sample.side_effect = lambda *args: (b'rgb',b'depth',b'full',{}, {},time.monotonic_ns())

    def test_no_detection_preflight_then_resource_and_frame_reset(self):
        self.set_sample_completed_now()
        v = self.session
        warmup = v.warmup(b'full',228,.456)
        self.assertEqual(warmup['status'],'WARMUP_COMPLETE')
        self.assertEqual(warmup['frame_id'],-2)
        self.assertFalse(v.c.consume.called)
        preflight = v.preflight_capture(b'full',228,.456)
        self.assertEqual(preflight['detection_status'],'no_detection')
        self.assertTrue(preflight['consumer_completed'])
        self.assertEqual(preflight['frame_id'],-1)
        self.assertTrue(v.c.gate.by_method['V1'].pending)
        old_be = v.resource_identity.copy()
        old_tracker,old_gate = v.c.tracker,v.c.gate
        reset = v.begin_run()
        self.assertEqual(old_be,reset['resource_identity'])
        self.assertTrue(reset['scheduler_reset'])
        self.assertIsNot(v.c.tracker, old_tracker)
        self.assertIsNot(v.c.gate, old_gate)
        self.assertIsNone(v.c.tracker.last_evidence['V1'])
        self.assertFalse(v.c.gate.by_method['V1'].pending)
        formal = v.capture(b'full',228,.456,'initial_observe')
        self.assertEqual(formal['frame_id'],0)
        self.assertEqual(formal['sequence_phase'],'RUN')
        self.assertNotEqual(preflight['frame_uid'],formal['frame_uid'])
        self.assertEqual(v._sample.call_count,3)
        self.assertEqual(v.c.infer.call_count,3)
        self.assertEqual(v.c.consume.call_count,2)
        self.assertFalse(v.due(33))
        self.assertTrue(v.due(34))
        self.assertTrue(v.close()['frame_count']==1)
        self.assertEqual(v.camera.close.call_count,1)

    def test_predicted_inference_error_with_full_chain_never_ready(self):
        self.set_sample_completed_now()
        v = self.session
        v.warmup(b'full',228,.456)
        import time
        def fault(*args):
            ns=time.monotonic_ns()
            return dict(status='inference_error',error='wrapper',exception_chain='chain',
                        accepted_detector_anchor=False,inference_started_ns=ns,inference_complete_ns=ns),None
        v.c.infer.side_effect=fault
        with self.assertRaisesRegex(RuntimeError,'VISUAL_FRAME_INFERENCE_ERROR: chain'):
            v.preflight_capture(b'full',228,.456)
        self.assertFalse(v.c.consume.called)
        self.assertFalse(v.preflight_completed)
        with self.assertRaisesRegex(RuntimeError,'VISUAL_RUN_BEFORE_END_TO_END_PREFLIGHT'):
            v.begin_run()
        det, = decode_rows(v.out/'detections.jsonl')
        frame, = decode_rows(v.out/'frames.jsonl')
        self.assertEqual(det['exception_chain'],'chain')
        self.assertTrue(frame['frame_dropped'])
        self.assertEqual(v.close()['inference_error_count'],1)
        self.assertFalse(v.formal_out.exists())

    def test_broken_consumer_is_not_recorded_as_ready(self):
        self.set_sample_completed_now()
        v=self.session
        v.warmup(b'full',228,.456)
        v.c.consume.side_effect=ValueError('quality consumer issue')
        with self.assertRaisesRegex(ValueError,'quality consumer issue'):
            v.preflight_capture(b'full',228,.456)
        frame, = decode_rows(v.out/'frames.jsonl')
        self.assertTrue(frame['frame_dropped'])
        self.assertIn('ValueError: quality consumer issue',frame['terminal_reason'])
        self.assertIsNone(frame['processing_completed_ns'])
        self.assertFalse(v.preflight_completed)

    def test_cache_creation_once_and_bound_to_same_output(self):
        with patch.dict(os.environ,{},clear=True):
            built=vision.use_local_caches(self.root)
            self.assertEqual(built,vision.use_local_caches(self.root))
            self.assertEqual(os.environ['XDG_CACHE_HOME'],str(built/'cache'))
            with self.assertRaisesRegex(RuntimeError,'VISION_CACHE_OWNER_MISMATCH'):
                vision.use_local_caches(self.root/'elsewhere')


if __name__=='__main__':
    unittest.main(verbosity=2)
