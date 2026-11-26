"""Directed pure handoff checks. No MuJoCo, weights, render, or owner calls."""
import argparse
import importlib.util
from pathlib import Path
import sys
import types
import unittest


def load(package, child, path):
    spec=importlib.util.spec_from_file_location(f'{package}.{child}',path)
    mod=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=mod
    spec.loader.exec_module(mod)
    return mod


OPTIONS=None
ARBITRARY_RUN='formal_pilot02_test'


class RuntimeGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pkg='test_observation_gate'
        sys.modules[pkg]=types.ModuleType(pkg)
        load(pkg,'research_control_handoff',OPTIONS.handoff_helper)
        cls.gate=load(pkg,'research_observation_pilot',OPTIONS.worker)

    def row(self):
        return dict(detection_status='no_detection',sequence_phase='PREFLIGHT',frame_id=-1,frame_uid='session-precheck',
            run_id=ARBITRARY_RUN,source_step=228,delivery_step=228,source_time_s=self.gate.START_TIME,
            delivery_time_s=self.gate.START_TIME,camera_id='unknown_rgbd',camera_numeric_id=0,detection_scheduled=True,
            consumer_completed=True,capture_started_ns=1,capture_complete_ns=2,rgbd_persisted_ns=3,
            enqueue_ns=4,inference_started_ns=5,inference_complete_ns=6,published_ns=7,received_ns=8,
            used_ns=9,processing_completed_ns=10)

    def reset(self):
        return dict(status='RUN_SEQUENCE_READY',first_run_frame_id=0,preflight_frame_uid='session-precheck',
            prior_data_reused_as_formal_exposure=False,scheduler_reset=True,consumer_history_reset=True,
            tracker_and_q1_histories_reset=True,resources_reused=True,reset_monotonic_ns=11)

    def test_real_yolo_negative_and_other_normal_returns_are_ready(self):
        for status in ('no_detection','qualified_anchor','accepted_mask_quality_failed'):
            packet=self.row()
            packet['detection_status']=status
            self.assertTrue(self.gate.validate_preflight_frame(packet,ARBITRARY_RUN,0))

    def test_error_status_blocks_even_when_all_time_fields_exist(self):
        packet=self.row()
        packet['detection_status']='inference_error'
        with self.assertRaisesRegex(ValueError,'OBS_PREFLIGHT_DETECTION_FAILURE'):
            self.gate.validate_preflight_frame(packet,ARBITRARY_RUN,0)

    def test_current_frame_identity_and_actual_consumption_required(self):
        for key,value in [('delivery_step',230),('consumer_completed',False),('camera_numeric_id',1),
                          ('frame_id',0),('run_id','some_other_attempt'),('detection_scheduled',False)]:
            packet=self.row();packet[key]=value
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,'OBS_PREFLIGHT_FRAME_IDENTITY_OR_CONSUMPTION'):
                self.gate.validate_preflight_frame(packet,ARBITRARY_RUN,0)

    def test_publication_must_precede_actual_consumer(self):
        packet=self.row();packet['published_ns']=10
        with self.assertRaisesRegex(ValueError,'OBS_PREFLIGHT_TIME_ORDER'):
            self.gate.validate_preflight_frame(packet,ARBITRARY_RUN,0)

    def test_phase_reset_requires_reused_resources_and_clean_formal_history(self):
        self.assertTrue(self.gate.validate_sequence_reset(self.reset(),self.row()))
        for key,value in [('tracker_and_q1_histories_reset',False),('consumer_history_reset',False),
                          ('scheduler_reset',False),('resources_reused',False),('first_run_frame_id',1),
                          ('prior_data_reused_as_formal_exposure',True),('reset_monotonic_ns',8)]:
            reset=self.reset();reset[key]=value
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,'OBS_SEQUENCE_RESET_NOT_EVIDENCED'):
                self.gate.validate_sequence_reset(reset,self.row())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--worker',type=Path,required=True)
    parser.add_argument('--handoff-helper',type=Path,required=True)
    OPTIONS=parser.parse_args()
    unittest.main(argv=[sys.argv[0],'-v'])
