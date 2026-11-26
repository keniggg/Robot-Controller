"""Render archived r27 physical states with MuJoCo, without advancing dynamics."""
import argparse
import os
from pathlib import Path
import sys

from eval_grip01 import TRIALS, load, ref, sha, verified_source_data, write_json


def runtime(worktree):
    os.environ["MUJOCO_GL"] = "egl"
    os.environ["PYOPENGL_PLATFORM"] = "egl"
    os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
    os.environ["LP_NUM_THREADS"] = "2"
    vendor = worktree / "simulation_validation/vendor/pyopengl_3_1_7"
    if vendor.is_dir():
        sys.path.insert(0, str(vendor))
    runtime_path = worktree / ".runtime/mujoco-3.2.3"
    sys.path.insert(0, str(runtime_path))
    import mujoco as mj

    if mj.__version__ != "3.2.3":
        raise ValueError("Expected existing MuJoCo 3.2.3 runtime")
    def forbid_step(*args, **kwargs):
        raise RuntimeError("Offline screenshot path forbids physics stepping")
    for name in ("mj_step", "mj_step1", "mj_step2", "mj_Euler", "mj_RungeKutta", "mj_implicit"):
        if hasattr(mj, name):
            setattr(mj, name, forbid_step)
    return mj


def snapshot_indices(evidence):
    metrics = evidence["metrics"]
    if not metrics:
        return []
    stops = [
        ("before_stop", metrics["request_step"]),
        ("first_applied_reference_post_step", metrics["first_write_applied_to_step"]),
        ("stop_dwell_confirmed", metrics["stop_confirmed_step"]),
        ("hold_window_end", metrics["hold_window"]["end_step"] if metrics["hold_window"] else None),
    ]
    return [(name, idx) for name, idx in stops if idx is not None]


def render_trial(root, trial, mj, output):
    from PIL import Image
    import numpy as np

    evidence = load(root / "evaluation" / f"{trial}.json")
    indices = snapshot_indices(evidence)
    if not indices:
        return []
    files, trace, result, model_sha, _ = verified_source_data(root, trial)
    model_path = files["model"]
    scene = load(files["scene"])
    if scene["model_sha256"] != model_sha:
        raise ValueError("Screenshot model/scene identity differs")
    for name, digest in scene["files"].items():
        path = (model_path.parent / name).resolve()
        if model_path.parent.resolve() not in path.parents or sha(path) != digest:
            raise ValueError("Scene assets differ from recorded manifest")
    model = mj.MjModel.from_xml_path(str(model_path))
    data = mj.MjData(model)
    if mj.mj_stateSize(model, scene["state_spec"]) != scene["state_size"]:
        raise ValueError("Frozen state schema differs")
    def body(name):
        ident = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, name)
        if ident < 0:
            raise ValueError("Missing source A body " + name)
        return ident
    left, right, target = (body(n) for n in ("Link7", "Link8", "diagnostic_target"))
    camera = mj.MjvCamera()
    camera.type = mj.mjtCamera.mjCAMERA_FREE
    camera.azimuth = 126.0
    camera.elevation = -22.0
    camera.distance = .19
    dimensions = (640, 480)
    if min(model.vis.global_.offwidth, dimensions[0]) != dimensions[0] or min(model.vis.global_.offheight, dimensions[1]) != dimensions[1]:
        raise ValueError("Original model offscreen buffer is smaller than requested")
    results = []
    trial_out = output / trial
    trial_out.mkdir(exist_ok=False)
    with mj.Renderer(model, dimensions[1], dimensions[0]) as renderer:
        from OpenGL import GL
        renderer_name = GL.glGetString(GL.GL_RENDERER).decode()
        for label, step in indices:
            row = trace[step - 1]
            state = np.asarray(row["state"], dtype=float)
            if state.shape != (scene["state_size"],) or not np.isfinite(state).all():
                raise ValueError("Invalid recorded integration state")
            mj.mj_setState(model, data, state, scene["state_spec"])
            position = data.qpos.copy()
            velocity = data.qvel.copy()
            controls = data.ctrl.copy()
            stamp = data.time
            mj.mj_forward(model, data)
            if (not np.array_equal(position, data.qpos) or not np.array_equal(velocity, data.qvel)
                    or not np.array_equal(controls, data.ctrl) or data.time != stamp or stamp != row["simulation_time_sec"]):
                raise ValueError("Rendering forward evaluation modified the recorded physical state")
            # A diagnostic third-person camera centers the fingertips and box.
            # It is never the simulated wrist camera or a policy input.
            camera.lookat[:] = .34 * data.xpos[left] + .34 * data.xpos[right] + .32 * data.xpos[target]
            renderer.update_scene(data, camera=camera)
            image = Image.fromarray(renderer.render().copy())
            outfile = trial_out / f"{label}_step{step:04d}.png"
            if outfile.exists():
                raise FileExistsError(outfile)
            image.save(outfile)
            results.append({
                "trial_id": trial, "phase_marker": label, "source_step": step, "source_time_s": stamp,
                "source_run_id": result["run_id"], "source_trajectory": ref(root, files["trajectory"]),
                "source_scene": ref(root, files["scene"]), "model": ref(root, model_path),
                "protocol": ref(root, root / "configs/protocol.json"),
                "execution_source": ref(root, root / "source/execution_manifest.json"),
                "processing_script": ref(root, Path(__file__).resolve()),
                "evaluation_receipt": ref(root, root / "evaluation" / f"{trial}.json"),
                "output": ref(root, outfile),
                "capture_kind": "A recorded physical state rendered from an external free camera",
                "sum_rerender_physics_steps": 0, "forward_state_invariant": True,
                "camera": {"azimuth_deg": camera.azimuth, "elevation_deg": camera.elevation,
                           "distance_m": camera.distance, "lookat_m": camera.lookat.tolist()},
                "renderer": renderer_name, "software": "MuJoCo " + mj.__version__,
                "scope": "simulation-derived; abstract tactile; r27 component object; external display only",
            })
    return results


def render(root, worktree):
    exist = [t for t in TRIALS if (root / "evaluation" / f"{t}.json").is_file()]
    output = root / "screenshots"
    output.mkdir(exist_ok=True)
    to_render = [t for t in exist if snapshot_indices(load(root / "evaluation" / f"{t}.json"))]
    mj = runtime(worktree) if to_render else None
    rows = [image for trial in to_render for image in render_trial(root, trial, mj, output)]
    write_json(output / "manifest.json", {"camera_input_policy": "outside viewing path, never consumed by R0/E04",
        "physics_steps_during_render": 0, "assessed_trials": exist, "rendered_trials": to_render, "images": rows})
    print(f"{len(rows)} archived state screenshots; no physics steps during rendering")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--worktree", type=Path, required=True)
    args = parser.parse_args()
    render(args.root.resolve(strict=True), args.worktree.resolve(strict=True))
