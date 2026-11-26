import unittest
from test_supervisor import STEP, FIXTURE, Supervisor, sample, freeze
class Continuity(unittest.TestCase):
    def test_missing_reference_index_is_unknown(self):
        s=Supervisor(FIXTURE)
        r=sample(0);r['index']=None
        out=s.evaluate(r)
        self.assertIn('PATH_INDEX_UNOBSERVED',out['reasons'])
        self.assertEqual('UNKNOWN',out['decision'])
    def test_missing_intermediate_velocity_does_not_complete_dwell(self):
        s=Supervisor(FIXTURE)
        for row in [sample(0,stop_request_id='epoch'),freeze(1)]:
            s.evaluate(row)
        old=freeze(2);old['feedback_stamp']['sample_ns']-=STEP
        self.assertIsNone(s.evaluate(old)['confirmed_quiet_feedback_sim_ns'])
        gap=s.evaluate(freeze(3))
        self.assertIn('STOP_DWELL_FEEDBACK_GAP',gap['reasons'])
        self.assertIsNone(gap['confirmed_quiet_feedback_sim_ns'])
        self.assertIsNotNone(s.evaluate(freeze(4))['confirmed_quiet_feedback_sim_ns'])

    def test_unidentified_finger_feedback_cannot_confirm_eight_axis_stop(self):
        s=Supervisor(FIXTURE)
        s.evaluate(sample(0,stop_request_id='epoch'))
        s.evaluate(freeze(1))
        r=freeze(2);r['axis_order']=None
        out=s.evaluate(r)
        self.assertIn('STOP_AXIS_OR_TRAJECTORY_UNBOUND',out['reasons'])
        self.assertIsNone(out['confirmed_quiet_feedback_sim_ns'])
        self.assertFalse(out['physical_motion_permission'])
