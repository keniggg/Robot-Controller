"""Create eight reproducible figures from P0 probes, code receipts and the P1 design."""
import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np

from study_p0 import check_root, load, save, sha

COLORS = ("#185769", "#b84a40", "#827122", "#497d77")
MODEL = "results/model_constraint_audit.json"
WORKSPACE = "kinematics/workspace_samples.json"
SCENE = "collision/frozen_scene_audit.json"
FIXTURE = "collision/software_fixture_traces.json"
SCHEMA = "certificates/schema.json"
CERT = "certificates/preflight_record.json"
INVALID = "certificates/invalidation_cases.json"
PLAN = "configs/p1_stop_plan.json"


def style(ax, xlabel=None, ylabel=None):
    ax.grid(alpha=.22, linewidth=.7, zorder=-5)
    ax.spines[["right", "top"]].set_visible(False)
    if xlabel:
        ax.set_xlabel(xlabel)
    if ylabel:
        ax.set_ylabel(ylabel)


def chart_1(root):
    m = load(root / MODEL)
    fig, panels = plt.subplots(1, 3, figsize=(12, 4.3), gridspec_kw={"width_ratios": [1.25, .8, 1]})
    joint = {j["joint_name"]: j for j in m["joints"] if j["public"]}
    actu = m["actuators"]
    for axis, indices, factor, unit in zip(panels[:2], [range(6), range(6, 8)], [1, 1000], ["rad", "mm"]):
        labels = []
        for y, i in enumerate(indices):
            a = actu[i]
            labels.append(a["joint"])
            axis.hlines(y, *(np.array(joint[a["joint"]]["position_range"]) * factor),
                        lw=7, color=COLORS[0], alpha=.35, label="Joint position" if y == 0 else None)
            axis.hlines(y, *(np.array(a["control_range"]) * factor), lw=2.2,
                        color=COLORS[1], label="Servo target" if y == 0 else None)
        axis.set_yticks(range(len(labels)), labels)
        axis.invert_yaxis()
        axis.legend(loc="best", frameon=False, fontsize=8)
        style(axis, "Position (" + unit + ")")
    panels[2].bar(np.arange(8) - .17, [a["kp"] for a in actu], .34, label="kp", color=COLORS[0])
    panels[2].bar(np.arange(8) + .17, [a["kv"] for a in actu], .34, label="kv", color=COLORS[2])
    panels[2].set_xticks(range(8), ["J1","J2","J3","J4","J5","J6","L","R"])
    panels[2].legend(frameon=False)
    style(panels[2], ylabel="Compiled coefficient (native units)")
    fig.suptitle("Frozen robot joint and position-servo constraints")
    arm, finger = actu[0]["force_range"], actu[6]["force_range"]
    fig.text(.5, .016, f"Effort limits: arm {arm[0]:g} to {arm[1]:g} Nm, "
             f"fingers {finger[0]:g} to {finger[1]:g} N. Certified rate limits unavailable.",
             ha="center", fontsize=8)
    return fig, {"joints": list(joint.values()), "actuators": actu}, [MODEL], "compiled_model_parameters"


def chart_2(root):
    g = load(root / MODEL)["gripper"]
    rows = g["geometry_probes"]
    fig, (ax, limits) = plt.subplots(1, 2, figsize=(10.6, 4.15))
    cmd = np.array([v["historical_command_gap_m"] for v in rows]) * 1000
    gap = np.array([v["q_gap_m"] for v in rows]) * 1000
    mesh = np.array([v["static_projected_collision_mesh_gap_m"] for v in rows]) * 1000
    ax.plot([0, 55], [0, 55], "--", color=".6", lw=1, label="Equal values")
    ax.scatter(cmd, gap, color=COLORS[0], s=48, label="Joint feedback", zorder=2)
    ax.scatter(cmd, mesh, facecolors="none", edgecolors=COLORS[1], s=100, label="Mesh projection", zorder=3)
    ax.legend(loc="upper left", frameon=False, fontsize=8)
    style(ax, "Archived command gap (mm)", "Static readback gap (mm)")
    names = ["Servo difference", "Joint algebraic difference", "Historical working guard"]
    rows_bound = [g["position_target_gap_range_m"], g["nominal_algebraic_joint_range_gap_m"],
                  g["previous_working_opening_m"]]
    for i, bounds in enumerate(rows_bound):
        limits.hlines(i, *(np.array(bounds) * 1000), lw=8, color=COLORS[i])
        limits.text(bounds[1] * 1000 + 2, i, f"{bounds[1] * 1000:.1f}", va="center", fontsize=9)
    limits.set_yticks(range(3), names)
    limits.set_xlim(-1, 115)
    limits.invert_yaxis()
    style(limits, "Opening (mm)")
    fig.suptitle("Three archived poses: command, joint feedback and mesh projection")
    return fig, g, [MODEL], "static_mesh_probes_and_historical_configuration"


def chart_3(root):
    source = load(root / WORKSPACE)
    xyz = np.array([v["world_position_m"] for v in source["samples"]])
    bounds = source["joint_position_bounds"]
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), gridspec_kw={"width_ratios": [1, 1, .86]})
    for ax, (u, v) in zip(axes, [(0, 2), (0, 1)]):
        names = ["World x (m)", "World y (m)", "World z (m)"]
        ax.scatter(xyz[:, u], xyz[:, v], s=7, color=COLORS[0], alpha=.42)
        ax.set_aspect("equal", adjustable="datalim")
        style(ax, names[u], names[v])
    for y in range(6):
        k = "Joint" + str(y + 1)
        axes[2].hlines(y, *bounds[k], lw=5, color=COLORS[2])
    axes[2].set_yticks(range(6), ["J" + str(i) for i in range(1, 7)])
    axes[2].invert_yaxis()
    style(axes[2], "Position limits (rad)")
    fig.suptitle(f"Link6 static FK samples within joint-coordinate bounds (n={len(xyz)})")
    fig.text(.5, .009, "Static sample cloud only. Collision, dynamics and reachability under control are not tested.", ha="center", fontsize=8)
    return fig, source, [WORKSPACE, MODEL], "static_fk_samples"


def chart_4(root):
    scene = load(root / SCENE)
    descriptions = {
        "robot_self": "Robot against robot",
        "arm_tabletop_plane": "Arm against support plane",
        "finger_tabletop_plane": "Fingers against support plane",
        "finger_target_proxy": "Fingers against target proxy",
        "arm_target_proxy": "Arm against target proxy",
    }
    counts = scene["coverage"]["pair_counts"]
    values = [{"name": label, "count": counts[key]} for key, label in descriptions.items()]
    fig, ax = plt.subplots(figsize=(9.5, 4.6))
    labels = [v["name"] for v in values]
    pair_counts = [v["count"] for v in values]
    ax.barh(range(len(values)), pair_counts, color=COLORS[0])
    ax.bar_label(ax.containers[-1], label_type="edge", padding=5)
    ax.set_yticks(range(len(values)), labels)
    ax.invert_yaxis()
    ax.set_xlim(0, max(1, max(pair_counts)) * 1.22)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    style(ax, "Geometry-pair count")
    ax.set_title("Coverage enumerated in the frozen collision scene")
    fig.text(.5, .025, "Supports outside the frozen plane and proxies are unverified.", ha="center", fontsize=8)
    return fig, values, [SCENE, "configs/collision_scene.json", MODEL], "frozen_scene_pair_audit"


def chart_5(root):
    fixture = load(root / FIXTURE)["cases"]["middle_penetration"]
    fig, ax = plt.subplots(figsize=(8.2, 4.55))
    x = np.array([v["time_s"] for v in fixture["dense_reference"]])
    y = 1000 * np.array([v["signed_clearance_m"] for v in fixture["dense_reference"]])
    ax.axhline(0, color=".35", lw=1)
    ax.fill_between(x, y, 0, where=y < 0, color=COLORS[1], alpha=.23, interpolate=True)
    ax.plot(x, y, color=COLORS[0], lw=2, label="Analytic signed clearance")
    ax.scatter(x[[0, -1]], y[[0, -1]], color=COLORS[2], s=42, zorder=3, label="Static endpoints")
    ax.axvline(fixture["result"]["witness"]["time_s"], color=COLORS[1], ls="--", lw=1,
               label="Swept-check witness")
    ax.legend(frameon=False)
    style(ax, "Path parameter time (s)", "Pair clearance (mm)")
    ax.set_title("Endpoint-safe path with interior collision (software fixture)")
    return fig, fixture, [FIXTURE], "software_fixture"


def layout_panels(title, groups, footer=""):
    fig, ax = plt.subplots(figsize=(10.8, 5.1))
    ax.axis("off")
    for index, (heading, details) in enumerate(groups):
        x0, y0 = .035 + (index % 2) * .50, .92 - (index // 2) * .42
        ax.text(x0, y0, heading, color=COLORS[0], transform=ax.transAxes,
                fontsize=12, weight="bold", va="top")
        ax.text(x0, y0 - .09, "\n".join(details), color=".21", transform=ax.transAxes,
                fontsize=9.8, linespacing=1.46, va="top", family="monospace")
    fig.suptitle(title)
    fig.text(.5, .020, footer, ha="center", fontsize=8)
    return fig


def chart_6(root):
    schema, cert = load(root / SCHEMA), load(root / CERT)
    record = schema["field_values"]
    groups = [
        ("Model and request", ["model_package_hash", "scene_hash", "start_state_hash / target_state_hash", "action_type / target_scope", "path_hash"]),
        ("Checker and validity", ["certificate_id", "checker_version / checker_code_hash", "issuer_id", "valid_from / valid_until", "verification_status"]),
        ("Limits", ["joint_position_bounds", "joint_velocity_bounds", "joint_acceleration_bounds", "gripper_opening_bounds", "gripper_velocity_bounds"]),
        ("Independent checks", ["kinematics_status", "continuous_collision_status", "dynamics_status", "minimum_collision_clearance", "collision_uncertainty_margin"]),
    ]
    for _, keys in groups:
        assert all(k in record for entry in keys for k in entry.split(" / "))
    fig = layout_panels("Offline motion-certificate record", groups,
                        "Hash bindings provide traceability. This P0 record carries no execution authority.")
    return fig, {"groups": groups, "record": record, "schema": schema, "draft": cert}, [CERT, SCHEMA], "implemented_data_structure"


def chart_7(root):
    sample = load(root / INVALID)
    cases = sample["cases"]
    fig, ax = plt.subplots(figsize=(10.4, 5))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    pad = .81 / max(len(cases), 1)
    ax.text(.035, .94, "Revalidation condition", weight="bold", transform=ax.transAxes)
    ax.text(.63, .94, "Verifier outcome", weight="bold", transform=ax.transAxes)
    for i, case in enumerate(cases):
        y = .87 - i * pad
        if i % 2 == 0:
            ax.add_patch(plt.Rectangle((.02, y - pad * .34), .96, pad, color="#eaf0ee", lw=0))
        a = case["case_id"].replace("_", " ").capitalize()
        b = case["observed_reason"] or case["observed_status"]
        ax.text(.035, y, a, fontsize=8, va="center")
        ax.text(.63, y, b, fontsize=7, va="center", color=COLORS[1], family="monospace")
    fig.suptitle("Motion-certificate invalidation checks (software fixtures)")
    return fig, cases, [INVALID, SCHEMA], "software_fixture"


def chart_8(root):
    plan = load(root / PLAN)
    fig, ax = plt.subplots(figsize=(11.2, 4.35))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 4)
    ax.axis("off")
    coords = [(1.7, 2.9), (5, 2.9), (8.3, 2.9), (8.3, 1.2), (5, 1.2), (1.7, 1.2)]
    for (x, y), stage in zip(coords, plan["stages"]):
        ax.text(x, y, stage["id"] + "  " + stage["title"], ha="center", va="center",
                color=COLORS[0], weight="bold", fontsize=10,
                bbox=dict(boxstyle="round,pad=.6", fc="#eaf0ee", ec=COLORS[0], lw=.8))
    for (x, y), (a, b) in zip(coords, coords[1:]):
        dx, dy = a - x, b - y
        start = (x + .35 * dx, y + .24 * dy)
        end = (a - .35 * dx, b - .24 * dy)
        ax.annotate("", end, start, arrowprops={"arrowstyle": "->", "color": ".35", "lw": 1.3})
    ax.text(5, .27, "HOLD until commissioning limits, scene, issuer and feedback evidence are approved",
            ha="center", color=COLORS[1], fontsize=9)
    fig.suptitle("Planned P1 no-object stop-response verification")
    return fig, plan, [PLAN, "results/dynamics_analysis.json"], "architecture_design"


def figures(root, destination):
    check_root(root)
    output = root / destination
    for child in ("thesis_png", "thesis_pdf", "source"):
        (output / child).mkdir(parents=True, exist_ok=True)
    settings = {"font.family": "DejaVu Sans", "font.size": 10, "figure.dpi": 130,
                "savefig.dpi": 210, "pdf.fonttype": 42, "axes.titleweight": "semibold"}
    entries = []
    script = str(Path(__file__).resolve().relative_to(root))
    with plt.rc_context(settings):
        for index, chart in enumerate((chart_1, chart_2, chart_3, chart_4, chart_5, chart_6, chart_7, chart_8), 1):
            fig, data, inputs, kind = chart(root)
            key = f"figure_{index:02d}"
            metadata = [{"path": p, "sha256": sha(root / p)} for p in [*inputs, script]]
            out = {
                "figure_id": key, "scope": kind, "source_files": metadata,
                "script": script, "plot_settings": settings, "outputs": {},
            }
            numerical = output / "source" / (key + ".json")
            save(numerical, {"figure_id": key, "scope": kind, "units_as_in_source": True,
                             "sources": metadata, "data": data})
            fig.tight_layout(rect=(0, .06, 1, .92))
            out["numeric_source"] = {"path": str(numerical.relative_to(root)), "sha256": sha(numerical)}
            for ext in ("png", "pdf"):
                path = output / ("thesis_" + ext) / (key + "." + ext)
                assert not path.exists()
                kwargs = {"metadata": {"CreationDate": None, "ModDate": None}} if ext == "pdf" else {}
                fig.savefig(path, **kwargs)
                out["outputs"][ext] = {"path": str(path.relative_to(root)), "sha256": sha(path)}
            plt.close(fig)
            entries.append(out)
    save(output / "figure_index.json", {"count": len(entries), "entries": entries})


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--destination", required=True, choices=["figures", "results/figure_rebuild"])
    a = p.parse_args()
    figures(a.root.resolve(strict=True), a.destination)
