"""Pure reference/owner checks. No MuJoCo import or physics invocation."""
import argparse
import ast
import copy
import importlib.util
import json
from pathlib import Path
import sys
import types
import unittest

import numpy as np

ARGS = None
PARENT_SHA = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
MODEL_SHA = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
GROUP = 'SIM-VT-SETTLE-03_20261119T161332Z_970a5b_constant_ref'
RUN = 'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf_hold'
ARM = ['Joint'+str(i) for i in range(1,7)]


def module(name,file):
    spec=importlib.util.spec_from_file_location(name,file)
    out=importlib.util.module_from_spec(spec)
    sys.modules[name] = out
    spec.loader.exec_module(out)
    return out


def sample(frozen,q,goal):
    frames=[]
    dt=.002
    for step in range(601):
        if step<50:
            pos=frozen; phase='initial_observe'
        elif step<300:
            u=(step-50)/250
            pos=frozen+(q-frozen)*(10*u**3-15*u**4+6*u**5)
            phase='transition'
        elif step<550:
            u=(step-300)/250
            pos=q+(goal-q)*(10*u**3-15*u**4+6*u**5)
            phase='motion'
        else:
            pos=goal; phase='terminal_hold'
        frames.append(dict(step=step,elapsed_simulation_s=dt*step,phase=phase,arm_position_rad=pos.tolist(),
            arm_velocity_rad_s=[0.]*6,arm_acceleration_rad_s2=[0.]*6))
    return dict(samples=frames,joint_names=ARM,fixed_finger_ctrl_m=[-.025,.025],dt_s=.002,
        source_group_id=GROUP,continuation_of=RUN,limits=dict(arm_velocity_rad_s=[.25]*6,arm_acceleration_rad_s2=[.75]*6),
        checkpoints=dict(transition_end=300,motion_mid=425,end=600))


class ScheduleChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root=ARGS.root
        scratch=ARGS.worker_dir or root/'source/worktree/simulation_validation'
        pkg=types.ModuleType('observation_worker_test_pkg')
        sys.modules[pkg.__name__] = pkg
        prefix=f'{pkg.__name__}.'
        module(prefix+'research_control_handoff',root/'source/worktree/simulation_validation/research_control_handoff.py')
        cls.module=module(prefix+'research_observation_pilot',scratch/'research_observation_pilot.py')
        cls.worker_path = scratch/'a_physics_worker.py'
        cls.source=json.loads((root/'evidence/observed_start.json').read_bytes())
        cls.npy_source=np.asarray(cls.source['ctrl'])
        cfg=json.loads((root/'configs/last_applied_reference.json').read_bytes())
        cls.bounds=np.asarray([r['command_limits'] for r in cfg['observed_channels']])
        q=np.asarray([cls.source['robot_named_qpos'][k] for k in ARM])
        cls.nominal=sample(cls.npy_source[:6],q,q+[-.003,0,0,0,0,0])
        cls.native=dict(status='PASS',reference_sha256='test_schedule',source_sha256=PARENT_SHA,source_step=228,
            source_time_s=.45600000000000035,model_sha256=MODEL_SHA,original_native_planned=True,
            original_native_retimed=True,post_transition_dense_fcl_pass=True,all_reference_fcl_valid=True,
            native_trajectory_duration_s=.5,checked_reference_count=601)

    def verify(self, case=None, native=None):
        return self.module.sampled_schedule(np,case or self.nominal,native or self.native,self.source,
                                           self.bounds,'test_schedule',PARENT_SHA)

    def test_first_and_later_reference_are_immutable_inputs(self):
        samples,packet,_=self.verify()
        self.assertEqual(packet[0].tobytes(),self.npy_source.tobytes())
        for row in packet:
            self.assertEqual(row[-2:].tobytes(),self.npy_source[-2:].tobytes())
        self.assertNotEqual(packet[0,2],packet[300,2])
        self.assertFalse(packet.flags.writeable)

    def test_actual_first_as_reference_is_rejected(self):
        case=copy.deepcopy(self.nominal)
        case['samples'][0]['arm_position_rad']=[self.source['robot_named_qpos'][k] for k in ARM]
        with self.assertRaisesRegex(ValueError,'OBS_FIRST_REFERENCE_DISCONTINUITY'):
            self.verify(case)

    def test_even_symmetric_appended_finger_command_outside_immutable_pair_is_rejected(self):
        case=copy.deepcopy(self.nominal)
        case['fixed_finger_ctrl_m']=[-.025000001,.025000001]
        with self.assertRaisesRegex(ValueError,'OBS_SCHEDULE_SCOPE_MISMATCH'):
            self.verify(case)

    def test_numerically_unsafe_applied_acceleration_rejected(self):
        case=copy.deepcopy(self.nominal)
        case['samples'][401]['arm_position_rad'][2]+=.00002
        with self.assertRaisesRegex(ValueError,'OBS_SCHEDULE_APPLIED_REFERENCE_RATE_LIMIT'):
            self.verify(case)

    def test_native_admission_exact_count_and_shas(self):
        for key,changed in [('checked_reference_count',599),('reference_sha256','wrong'),('source_step',128)]:
            native=copy.deepcopy(self.native);native[key]=changed
            code='OBS_SCHEDULE_SCOPE_MISMATCH' if key=='checked_reference_count' else 'OBS_NATIVE_ADMISSION_MISMATCH'
            with self.assertRaisesRegex(ValueError,code):
                self.verify(native=native)

    def test_only_the_original_worker_can_step_and_write_reference(self):
        worker=ast.parse(self.worker_path.read_text())
        adapter=ast.parse(Path(self.module.__file__).read_text())
        for name in ('mj_step','_command_arm_joint_positions'):
            self.assertFalse(any(isinstance(n,ast.Attribute) and n.attr==name for n in ast.walk(adapter)))
        owner_names={'original_owner_step','original_owner_reference'}
        self.assertEqual(owner_names,{n.name for n in ast.walk(worker) if isinstance(n,ast.FunctionDef) and n.name in owner_names})
        dynamic_mutations=[n for n in ast.walk(adapter) if isinstance(n,ast.Attribute) and n.attr in ('qpos','qvel','ctrl')
                          and isinstance(n.ctx,ast.Store)]
        self.assertFalse(dynamic_mutations)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--worker-dir',type=Path)
    ARGS=p.parse_args()
    unittest.main(argv=[sys.argv[0],'-v'])
