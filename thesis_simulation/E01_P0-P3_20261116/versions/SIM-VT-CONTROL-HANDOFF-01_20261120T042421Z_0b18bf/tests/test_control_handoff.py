"""Directed integrity checks for the simulation-only continuation interface."""
import ast
import inspect
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'source/worktree'))
from simulation_validation import research_control_handoff as h


class Handoff(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r=json.loads((ROOT/'evidence/settle03_restore_independent_link.json').read_bytes())['recomputed']
        cls.s=json.loads((ROOT/'evidence/settled_snapshot.json').read_bytes())
        cls.geometry=json.loads((ROOT/'evidence/geometry_envelope.json').read_bytes())
        cls.legal_range=np.array([[-2.16,2.16],[-1.57,1.57],[-.5,2.35619],[-3.14,3.14],
             [-1.57,1.5],[-3.14,3.14],[-.025,0.],[0.,.025]])
        cls.mechanical=cls.legal_range.copy(); cls.mechanical[-2,0]=-.05;cls.mechanical[-1,1]=.05
        cls.q=np.asarray(cls.r['robot_qpos']);cls.ctrl=np.asarray(cls.r['actuator_position_reference'])

    def test_real_bilateral_feedback_is_separately_addressable(self):
        self.assertEqual(h.NAMES[-2:],('left_finger','right_finger'))
        self.assertTrue(np.array_equal(self.q,self.s['qpos'][:8]))
        self.assertNotEqual(self.q[-2],-self.q[-1])
        self.assertGreater(self.q[-1],self.ctrl[-1])

    def test_unchanged_control_bounds_reject_measured_right_as_command(self):
        self.assertTrue(h.command_legal(np,self.ctrl,self.legal_range))
        self.assertFalse(h.command_legal(np,self.q,self.legal_range))

    def test_same_raw_state_fits_original_mechanical_range(self):
        self.assertTrue(h.feedback_legal(np,self.q,self.mechanical))
        new=self.q.copy(); new[-1]=.05000001
        self.assertFalse(h.feedback_legal(np,new,self.mechanical))

    def test_binary_restore_comparison_detects_change(self):
        full=np.array(self.s['state'])
        self.assertEqual(len(full),146)
        self.assertEqual(full[0],h.T)
        self.assertTrue(h.b64_equal(np,full,self.s['state']))
        changed=full.copy(); changed[6]=np.nextafter(changed[6],np.inf)
        self.assertFalse(h.b64_equal(np,full,changed))

    def test_callback_only_original_owner_and_ref_continuity(self):
        # AST verifies the new branch delegates to original control owner.
        path=ROOT/'source/worktree/simulation_validation/a_physics_worker.py'
        if not path.exists():
            path=ROOT/'source/portable_worker_src/a_physics_worker.py'
        worker=ast.parse(path.read_bytes())
        names={n.name:n for n in ast.walk(worker) if isinstance(n,ast.FunctionDef)}
        for callback, attr in [('original_owner_step','mj_step'),('original_owner_reference','_command_arm_joint_positions')]:
            body=names[callback].body
            self.assertEqual(len(body),1)
            call=body[0].value
            self.assertEqual(call.func.attr,attr)
        module=ast.parse(inspect.getsource(h))
        direct=[n for n in ast.walk(module) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)
          and n.func.attr in ('mj_step','_command_arm_joint_positions')]
        self.assertEqual(direct,[])
        start=self.ctrl.copy()
        for _ in range(12):
            update=start.copy()
            self.assertTrue(h.b64_equal(np,update,self.ctrl))
        update[-1]=np.nextafter(update[-1],0.)
        self.assertFalse(h.b64_equal(np,update,self.ctrl))

    def test_plan_budget_and_windows(self):
        self.assertEqual(h.BUDGET['max_steps']*h.BUDGET['dt_s'],2.)
        self.assertEqual(h.BUDGET['midpoint_step'],500)
        self.assertEqual((h.STILL['samples']-1)*h.BUDGET['dt_s'],h.STILL['duration_s'])
        self.assertEqual(h.STILL['arm_window_drift_rad'],h.STILL['arm_speed_rad_s']*.2)
        self.assertEqual(h.STILL['finger_window_drift_m'],h.STILL['finger_speed_m_s']*.2)


if __name__=='__main__':
    unittest.main()
