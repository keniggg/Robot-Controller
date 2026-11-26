"""Run unchanged source-pinned original guards on software fixture objects.

No model compilation, MuJoCo step, MoveIt, ROS, altered source or motion
authorization. The guard's generated records are temporary test records.
"""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest

import numpy as np

PARENT = (Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
          / "SIM-VT-SETTLE-01_20261119T104528Z_adc61f")
PINNED = {
    "evidence": "ed1fc2dadc7e7051f6fd46395406141ab01a692a3c8c64dec884a5731a297171",
    "a_model_semantics": "7708fb633f5923af9e673ca09624b3abc786fa2cde8b2031feaf08c1c5dcbfd9",
    "a_dynamic_model": "39f98b3754a9b0caf0c4735b852f99c3235e1fe3de1684aacb78015089b9848c",
    "research_carton_scene": "82a54a6a7853a7be36e6adc28aa8958d1bc3459b5d315f1c33f72a62f95db193",
    "trajectory_component": "9f594f2330623aace3af35e71de86597b02544a6d05b75410f5b25e9f5231e16",
}
PACKAGE = "_settle02_pinned_original_test"
SCOPE = PARENT / "source/worktree/simulation_validation"
MODEL = "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57"


def load_pinned_originals():
    # Prevalidate all source bytes before executing any import. No source root
    # is added to sys.path, and the package has no filesystem module discovery.
    sources = {}
    for name, digest in PINNED.items():
        path = SCOPE / (name + ".py")
        source = path.read_bytes()
        if hashlib.sha256(source).hexdigest() != digest:
            raise ValueError("original source identity mismatch: " + str(path))
        sources[name] = (path, source)
    root = ModuleType(PACKAGE)
    root.__path__ = []
    sys.modules[PACKAGE] = root
    for name, (path, source) in sources.items():
        fqname = PACKAGE + "." + name
        module = ModuleType(fqname)
        module.__package__ = PACKAGE
        module.__file__ = str(path)
        sys.modules[fqname] = module
        setattr(root, name, module)
        exec(compile(source, str(path), "exec"), vars(module))
    return root.research_carton_scene, root.trajectory_component.motion_contact_failure


def pair(distance_m=0., **extra):
    fields = dict(target_support=True, body1="detected_support", body2="diagnostic_target",
                  distance_m=distance_m)
    return dict(fields, **extra)


class OriginalGuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original, motion = load_pinned_originals()
        cls.motion = staticmethod(motion)

    def evaluate(self, pairs, **changes):
        with tempfile.TemporaryDirectory(prefix="settle02_original_guard_fixture_") as tmp:
            output = Path(tmp)
            initial_scene = output / "synthetic_initial.json"
            initial_scene.write_text('{"evidence_kind":"SOFTWARE_FIXTURE"}', encoding="utf-8")
            n = 8
            model = SimpleNamespace(jnt_qposadr=np.arange(n),
                                    jnt_range=np.tile([-1., 1.], (n, 1)),
                                    actuator_ctrlrange=np.tile([-1., 1.], (n, 1)))
            ctx = dict(model=model, np=np, targets=np.zeros(n), joints=np.arange(n),
                       scene=output / "unused.xml", manifest=dict(model_sha256=MODEL))
            state = dict(time=0., qpos=np.zeros(n + 7), qvel=np.zeros(n + 6), ctrl=np.zeros(n))
            data = SimpleNamespace(**dict(state, ncon=len(pairs), **changes))
            args = SimpleNamespace(initial_scene=initial_scene, opening_m=.02)
            got = None
            try:
                self.original.check_initial(ctx, data, pairs, .02, self.motion, args)
            except ValueError as exc:
                got = str(exc)
            receipt = json.loads((output / "research_carton_initial.json").read_text())
            self.assertEqual(receipt["reason"], got)
            self.assertEqual(receipt["passed"], got is None)
            self.assertEqual(receipt["mj_step_calls"], 0)
            return got

    def test_initial_requires_contact(self):
        self.assertEqual(self.evaluate([]), "RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING")

    def test_original_keeper_keeps_robot_contact(self):
        unsafe = pair(target_support=False, body1="Link7", body2="detected_support")
        self.assertEqual(self.evaluate([pair(), unsafe]), "PREGRASP_UNEXPECTED_PHYSICAL_CONTACT")

    def test_original_support_penetration_scope_and_boundary(self):
        self.assertIsNone(self.evaluate([pair(-1e-9)]))
        self.assertEqual(self.evaluate([pair(-1.000001e-9)]),
                         "RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_PENETRATION")
        self.assertEqual(self.evaluate([pair(-.000127)]),
                         "RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_PENETRATION")

    def test_original_contact_subguard_not_a_solved_force_check(self):
        unsolved = pair(efc_address=-1, active=False, normal_force_n=0.)
        self.assertIsNone(self.evaluate([unsolved]))
        self.assertIsNone(self.original.require_stationary_contact([unsolved], self.motion))

    def test_original_requires_exact_reference_and_zero_velocity(self):
        nonzero_v = np.zeros(14)
        nonzero_v[10] = 1e-12
        changed_q = np.zeros(15)
        changed_q[2] = 1e-12
        for changed in (dict(qvel=nonzero_v), dict(qpos=changed_q)):
            self.assertEqual(self.evaluate([pair()], **changed),
                             "RESEARCH_CARTON_INITIAL_STATE_REFERENCE_MISMATCH")

    def test_original_guards_clock_and_nonfinite_state(self):
        self.assertEqual(self.evaluate([pair()], time=.002),
                         "RESEARCH_CARTON_INITIAL_STATE_CLOCK_OR_NONFINITE")
        bad = np.zeros(15)
        bad[0] = float("nan")
        # Canonical evidence serialization disallows NaN. Check the original's
        # rejection-before-receipt path via a bad clock without overstating
        # anything about persistence for nonfinite original input.
        with self.assertRaises((ValueError, OSError)):
            self.evaluate([pair()], qpos=bad)


if __name__ == "__main__":
    unittest.main(verbosity=2)
