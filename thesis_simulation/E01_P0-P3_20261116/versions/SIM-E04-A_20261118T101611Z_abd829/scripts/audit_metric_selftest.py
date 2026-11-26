"""Synthetic metric self-test. Does not run or modify the actual replay controller."""
import unittest

import numpy as np

from audit_shadow import audit_events, candidate_switches


def fixture(change=6, next_change=30, delay=0):
    ids={"fold_id":"software_test","trial_id":"fixture","condition":"fixture",
         "source_group_id":"software_test","estimator_id":"fixture"}
    physical_dt=.002
    step=np.arange(0,40,5)
    acquired=step-delay
    clock={"decision_time_s":step*physical_dt,"decision_step":step,
           "source_step":acquired,"delivery_step":step,"delivery_time_s":step*physical_dt,
           "source_time_s":acquired*physical_dt}
    x=np.ones((len(step),7), dtype=float)
    x[:,5]=0
    meta={"events":[{"event":"second_side_contact","physics_step":change,"time_s":change*physical_dt,
                     "from_state":2,"to_state":3,"target_stop_step":next_change,
                     "target_stop_time_s":next_change*physical_dt}],"transitions":[]}
    return ids,clock,x,meta


class Audit(unittest.TestCase):
    def test_new_stop_separate_from_arrival(self):
        ids,clk,x,meta=fixture(change=6,delay=5)
        actions=["REQUEST_NEW_OBSERVATION"]*4+["STOP_CLOSING"]*4
        estimates=["right_only_contact"]*4+["bilateral_contact"]*4
        r=audit_events(meta,clk,x,actions,estimates,["fixture"]*8,[False]*8,ids,.3,1e-9)[0]
        self.assertAlmostEqual(r["physical_to_stop_ms"],28)
        self.assertAlmostEqual(r["first_legal_delivery_to_stop_ms"],10)
        self.assertFalse(r["previous_closing_permit"])

    def test_retained_stop_no_latency_credit(self):
        ids,clk,x,meta=fixture()
        actions=["STOP_CLOSING"]*8
        estimates=["bilateral_contact"]*8
        r=audit_events(meta,clk,x,actions,estimates,["fixture"]*8,[False]*8,ids,.3,1e-9)[0]
        self.assertIsNone(r["physical_to_stop_ms"])
        self.assertEqual(r["stop_assessment"],"preexisting_stop_retained")

    def test_unobserved_short_contact_no_credit(self):
        ids,clk,x,meta=fixture(change=6,next_change=7)
        r=audit_events(meta,clk,x,["STOP_CLOSING"]*8,["bilateral_contact"]*8,["fixture"]*8,[False]*8,ids,.3,1e-9)[0]
        self.assertEqual(r["scheduled_100hz_acquisitions"],0)
        self.assertEqual(r["evidence_status"],"no_100Hz_acquisition")
        self.assertIsNone(r["physical_to_stop_ms"])

    def test_reversal_requires_fixed_context(self):
        kwargs=dict(actions=["A","B","A"],permits=[False]*3,signatures=[()] *3,steps=[0,5,10],
                    physical=["bilateral_contact"]*11,timestamps=np.asarray([0.,.01,.02]),max_dwell=.1)
        self.assertEqual(len(candidate_switches(**kwargs)),1)
        kwargs["signatures"]=[(),("quality_change",),()]
        self.assertEqual(len(candidate_switches(**kwargs)),0)

    def test_pre_delivery_stop_no_event_latency(self):
        ids,clk,x,meta=fixture(change=6,delay=5)
        actions=["REQUEST_NEW_OBSERVATION"]*2+["STOP_CLOSING"]*6
        estimates=["right_only_contact"]*2+["bilateral_contact"]*6
        r=audit_events(meta,clk,x,actions,estimates,["fixture"]*8,[False]*8,ids,.3,1e-9)[0]
        self.assertEqual(r["stop_assessment"],"stop_suggestion_not_new_event_linked")
        self.assertIsNone(r["new_evidence_linked_stop_time_s"])


if __name__=="__main__":
    unittest.main(verbosity=2)
