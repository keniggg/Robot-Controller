"""Run one offline P0 stage with explicit API guards and a separate receipt."""
import argparse
from collections import Counter
import os
from pathlib import Path
import runpy
import sys
import unittest

from study_p0 import PROJECT, save

BARRED = (
    "mj_step", "mj_step1", "mj_step2", "mj_forward", "mj_forwardSkip",
    "mj_fwdActuation", "mj_fwdAcceleration", "mj_fwdConstraint",
    "mj_Euler", "mj_implicit", "mj_RungeKutta", "mj_setState",
)
COUNTED = (
    "mj_kinematics", "mj_comPos", "mj_fwdPosition", "mj_collision",
    "mj_jacBody", "mj_jacBodyCom", "mj_geomDistance",
)
READONLY_SUBPROCESS = {
    "findmnt", "dpkg-query", "ldconfig", "pkg-config", "fc-list", "fc-match",
    "ldd", "uname", "git",
}


def run(root, stage, script=None, script_args=(), test_pattern=None):
    counts = Counter()
    blocked = []
    errors = []
    sys.path.insert(0, str(root))
    sys.path.insert(0, str(PROJECT / "project/vendor/mujoco-3.2.3"))
    import mujoco

    before = {}
    for name in ("control", "passive", "contactfilter", "sensordata", "time",
                 "act_dyn", "act_gain", "act_bias"):
        getter = getattr(mujoco, "get_mjcb_" + name, None)
        if getter is not None:
            before[name] = getter() is None
    if not all(before.values()):
        raise RuntimeError("Native model callbacks are set")

    def block(name):
        def forbid(*args, **kwargs):
            blocked.append(name)
            raise RuntimeError("Disabled P0 interface: " + name)
        return forbid

    def count(name, function):
        def counted(*args, **kwargs):
            counts[name] += 1
            return function(*args, **kwargs)
        return counted

    for name in BARRED:
        if hasattr(mujoco, name):
            setattr(mujoco, name, block(name))
    for name in COUNTED:
        if hasattr(mujoco, name):
            setattr(mujoco, name, count(name, getattr(mujoco, name)))
    for name in before:
        setattr(mujoco, "set_mjcb_" + name, block("set_mjcb_" + name))

    def audit(event, values):
        if event.startswith("socket."):
            blocked.append(event)
            raise RuntimeError("New sockets are disabled in P0")
        if event == "subprocess.Popen":
            command = Path(os.fsdecode(values[0])).name
            if command not in READONLY_SUBPROCESS:
                blocked.append(event + ":" + command)
                raise RuntimeError("Unexpected subprocess in offline validation")
        if event == "open" and isinstance(values[0], (str, bytes)):
            path = os.fsdecode(values[0])
            if path.startswith("/dev/") and path not in {"/dev/null", "/dev/urandom"}:
                blocked.append(event + ":device")
                raise RuntimeError("Device access is disabled in P0")
    sys.addaudithook(audit)

    cases = None
    try:
        if script:
            source = root / script
            sys.argv = [str(source), *script_args]
            runpy.run_path(str(source), run_name="__main__")
        else:
            suite = unittest.defaultTestLoader.discover(str(root / "tests"), pattern=test_pattern)
            result = unittest.TextTestRunner(verbosity=2).run(suite)
            cases = {"run": result.testsRun, "failures": len(result.failures),
                     "errors": len(result.errors), "skipped": len(result.skipped)}
            if not result.wasSuccessful() or not result.testsRun:
                raise RuntimeError("Test stage failed or collected no cases")
    except BaseException as error:
        errors.append(repr(error))
        raise
    finally:
        save(root / f"audit/runtime_{stage}.json", {
            "stage": stage, "simulation_scope": "static query only", "mujoco_version": mujoco.__version__,
            "static_api_calls": dict(counts), "native_callbacks_initially_empty": before,
            "barred_api_or_hardware_attempts": blocked, "errors": errors, "unittest": cases,
            "physics_steps_executed": 0, "guarded_model_actuation_operations_executed": 0,
            "hardware_transport_operations_executed": 0,
        })
    if blocked:
        raise RuntimeError("A prohibited operation was attempted")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--stage", required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--script")
    group.add_argument("--tests")
    parser.add_argument("stage_arguments", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    run(args.root.resolve(strict=True), args.stage, args.script, args.stage_arguments[1:], args.tests)
