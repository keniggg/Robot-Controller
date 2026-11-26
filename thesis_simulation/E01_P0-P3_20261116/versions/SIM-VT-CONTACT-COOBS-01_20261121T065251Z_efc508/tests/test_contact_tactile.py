"""Targeted software fixtures. No simulator model, render, device, writer or integration."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

from simulation_validation.research_contact_tactile import (
    BILATERAL, MODEL_SHA, ContactStop, ContactTactile, guard_to_sensor,
)

VERSIONS = Path(sys.argv[1])
sys.argv.pop(1)
SOURCE_STEP = 228
SOURCE_T = .45600000000000035
RANGES = [(-3.,3.)]*6 + [(-.025,0.),(0.,.025)]
REFERENCE = [0.]*6 + [-.025,.025]
END = [0.]*6 + [-.024,.024]
LEFT = dict(target_finger=True,pad_region_qualified=True,active_force_contact=True,efc_address=0,
            body1="diagnostic_target",body2="Link7",distance_m=-0.00001,normal_force_n=.3)


def stamp(source_step):
    return SOURCE_T + (source_step-SOURCE_STEP)*.002


def packet(s, state="no_contact", usable=True):
    return dict(sample_id=f"test:{s}",sample_step=s,sample_time_s=stamp(s),
                delivery_step=s,delivery_time_s=stamp(s),contact_state=state,
                valid_nonzero=state!="no_contact",usable=usable,status="valid",decision_step=s,age_s=0.0)


class StopFixture(unittest.TestCase):
    def setUp(self):
        self.scratch=tempfile.TemporaryDirectory(prefix="contact-stop-tests-")
        self.stop=ContactStop(self.scratch.name,"run","trial","curve",REFERENCE,END,
                              SOURCE_STEP,SOURCE_T,500,rate_per_side_m_s=.003)
        self.step=SOURCE_STEP
        self.applied=REFERENCE
        self.no_feedback=packet(SOURCE_STEP)
        self.old_evaluations=0

    def tearDown(self):
        self.stop.close()
        self.scratch.cleanup()

    def advance(self, observation=None, velocity=None):
        t=stamp(self.step)
        def close_candidate():
            self.old_evaluations+=1
            return self.applied[:6]+[self.applied[-2]+.000005,self.applied[-1]-.000005]
        self.applied=list(self.stop.select(close_candidate,self.applied,self.step,t,
                                           observation or self.no_feedback))
        self.stop.written(self.applied,self.step,t)
        self.step+=1
        self.stop.feedback(self.applied,velocity or [0.]*8,self.applied[-1]-self.applied[-2],
                           self.step,stamp(self.step))

    def activate(self):
        self.advance()
        self.advance()

    def test_unilateral_pauses_and_confirms_two_independent_samples(self):
        self.activate()
        expect=list(self.applied)
        one=packet(self.step,"left_only_contact")
        self.stop.observe(self.step,stamp(self.step),one)
        self.assertFalse(self.stop.latched)
        prior_count=self.old_evaluations
        for _ in range(5):
            self.advance(one)
            self.assertEqual(self.applied,expect)
        self.assertEqual(self.old_evaluations,prior_count)
        two=packet(self.step,"left_only_contact")
        self.stop.observe(self.step,stamp(self.step),two)
        self.assertTrue(self.stop.latched)
        self.assertEqual(self.stop.reason,"R0_FIRST_CONTACT_CONFIRMED")
        req=self.step
        self.advance(two,[0.]*6+[.001,-.001])
        self.assertEqual(self.stop.takeover_source_step,req)
        self.assertIsNone(self.stop.stop_confirm_source_step)
        for _ in range(26):
            self.advance(two)
        self.assertEqual(self.stop.stop_confirm_source_step,req+27)
        self.assertEqual(self.old_evaluations,prior_count)
        self.assertEqual(self.applied,expect)
        self.stop.observe(self.step,stamp(self.step),packet(self.step))
        self.assertEqual(self.stop.termination_reason,"CONTACT_LOST_AFTER_LATCH")

    def test_bilateral_immediate_stop_on_single_fresh_packet(self):
        self.activate()
        self.stop.observe(self.step,stamp(self.step),packet(self.step,BILATERAL))
        self.assertTrue(self.stop.latched)
        self.assertEqual(self.stop.reason,"R0_FIRST_CONTACT_CONFIRMED")

    def test_expired_sample_latches_and_never_calls_old_curve_again(self):
        self.activate()
        expect=list(self.applied)
        fault={**packet(self.step),"usable":False,"status":"expired"}
        self.stop.observe(self.step,stamp(self.step),fault)
        self.assertTrue(self.stop.latched)
        self.assertEqual(self.stop.reason,"TACTILE_EXPIRED")
        calls=self.old_evaluations
        self.advance(fault)
        self.advance(packet(self.step))
        self.assertEqual(self.old_evaluations,calls)
        self.assertEqual(self.applied,expect)

    def test_missing_before_closure_disarms_zero_writes(self):
        with self.assertRaisesRegex(RuntimeError,"PRE_CLOSURE_DISARMED"):
            self.advance({**packet(self.step),"usable":False,"status":"missing"})
        self.assertEqual(self.old_evaluations,0)
        self.assertIsNone(self.stop.takeover_source_step)

    def test_boundary_exhaustion_without_reopening_curve(self):
        self.stop.closing_steps=3
        for _ in range(4):
            self.advance()
        self.stop.observe(self.step,stamp(self.step),self.no_feedback)
        self.assertEqual(self.stop.termination_reason,"BOUNDED_CLOSURE_EXHAUSTED")
        self.assertIsNone(self.stop.request_source_step)


class TactileFixture(unittest.TestCase):
    def test_only_qualified_solved_in_phase_force(self):
        zero=[dict(LEFT,efc_address=-1),dict(LEFT,pad_region_qualified=False),
              dict(LEFT,active_force_contact=False)]
        self.assertEqual(guard_to_sensor(zero,"limited_closure"),[])
        self.assertEqual(guard_to_sensor([LEFT],"approach"),[])
        self.assertEqual(len(guard_to_sensor([LEFT],"limited_closure")),1)
        with self.assertRaisesRegex(RuntimeError,"FINGER_SIDE"):
            guard_to_sensor([dict(LEFT,body2="palm")],"limited_closure")

    def test_exact_bundle_zero_nonzero_missing_and_receipts(self):
        with tempfile.TemporaryDirectory(prefix="contact-tactile-tests-") as scratch:
            observer=ContactTactile(scratch,VERSIONS,"run","trial",MODEL_SHA,SOURCE_STEP,SOURCE_T,RANGES,RANGES)
            self.assertEqual(observer.preflight()["physically_delivered_samples"],0)
            self.assertFalse(observer.ready(SOURCE_STEP,SOURCE_T))
            observer.reset()
            result=None
            for i in range(1,16):
                s=SOURCE_STEP+i
                result=observer.after_step(s,stamp(s),"limited_closure",{"joint_qpos":REFERENCE,
                     "joint_qvel":[0.]*8,"ctrl":REFERENCE,"aperture_m":.0499995,
                     "contact_pairs":[] if i<10 else [LEFT] if i<15 else None})
                if i==5:
                    self.assertTrue(result["usable"])
                    self.assertFalse(result["valid_nonzero"])
                    self.assertEqual(result["contact_state"],"no_contact")
                if i==10:
                    self.assertTrue(result["valid_nonzero"])
                    self.assertEqual(result["contact_state"],"left_only_contact")
                    self.assertEqual(result["left"],.5)
                    self.assertEqual(result["sample_step"],result["delivery_step"])
                if i==15:
                    self.assertFalse(result["usable"])
                    self.assertEqual(result["status"],"missing_due_sample")
            observer.close()
            ref=json.loads((Path(scratch)/"tactile_summary.json").read_bytes())
            self.assertEqual(ref["samples_attempted"],3)
            self.assertEqual(ref["packets_delivered"],2)
            self.assertEqual(ref["valid_nonzero_delivered"],1)
            self.assertEqual(ref["first_valid_nonzero_delivery"]["source_step"],SOURCE_STEP+10)


if __name__=="__main__":
    unittest.main(verbosity=2)
