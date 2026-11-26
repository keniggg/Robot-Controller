#!/usr/bin/env python3
"""Draw the archived settling and original-guard records without invoking MuJoCo."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


COLORS = {
    "ink": "#263746", "blue": "#27678e", "orange": "#ad572b",
    "green": "#287450", "pale_green": "#dceee3", "purple": "#735589",
    "grid": "#e1e8ec", "red": "#ac4339",
}


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def reference(path, root):
    path = path.resolve(strict=True)
    try:
        name = str(path.relative_to(root))
    except ValueError:
        name = str(path)
    return {"path": name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("An xyz observation requires three coordinates")
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError("An xyz observation requires finite numeric coordinates")
    return value


def first_value(row, keys):
    for key in keys:
        if key in row and row[key] is not None:
            return row[key]
    return None


def read_steps(path):
    with path.open(encoding="utf-8") as handle:
        rows = [json.loads(row) for row in handle if row.strip()]
    if not rows:
        raise ValueError("Settling trace has no observations")
    step = [v["step"] for v in rows]
    stamp = [v["simulated_seconds"] for v in rows]
    if (any(type(v) is not int or v < 0 for v in step)
            or any(b != a + 1 for a, b in zip(step, step[1:]))
            or any(not math.isfinite(v) for v in stamp)
            or any(b <= a for a, b in zip(stamp, stamp[1:]))):
        raise ValueError("Settling trace does not have consecutive, advancing physical clocks")
    flat = []
    initial = vector(rows[0]["target_pos_m"])
    for row in rows:
        pos, linear, angular = (vector(row[key]) for key in
            ("target_pos_m", "target_linear_velocity_m_s", "target_angular_velocity_rad_s"))
        contacts = row["support_contacts"]
        stable = row["stable_sample"]
        force = row["support_force_up_n"]
        if (not isinstance(contacts, list) or type(stable) is not bool
                or type(row["stable_streak"]) is not int or row["stable_streak"] < 0
                or (force is not None and (type(force) not in (int, float) or not math.isfinite(force)))):
            raise ValueError("Invalid support, force or stability observation")
        distances = [c["distance_m"] for c in contacts]
        flat.append({
            "step": row["step"], "simulated_seconds": row["simulated_seconds"],
            "target_x_m": pos[0], "target_y_m": pos[1], "target_z_m": pos[2],
            "height_difference_from_first_record_um": (pos[2] - initial[2]) * 1e6,
            "linear_velocity_x_m_s": linear[0], "linear_velocity_y_m_s": linear[1],
            "linear_velocity_z_m_s": linear[2], "linear_speed_m_s": math.sqrt(sum(v*v for v in linear)),
            "angular_velocity_x_rad_s": angular[0], "angular_velocity_y_rad_s": angular[1],
            "angular_velocity_z_rad_s": angular[2], "angular_speed_rad_s": math.sqrt(sum(v*v for v in angular)),
            "support_force_up_n": force, "support_contact_count": len(contacts),
            "active_support_contact_count": sum(c["active"] is True for c in contacts),
            "minimum_support_signed_distance_m": min(distances) if distances else None,
            "maximum_support_signed_distance_m": max(distances) if distances else None,
            "position_displacement_m": row.get("position_displacement_m"),
            "support_penetration_m": row.get("support_penetration_m"),
            "guard_failure": row.get("guard_failure"),
            "stable_sample": stable, "stable_streak": row["stable_streak"],
        })
    return rows, flat


def write_csv(path, rows, fields=None):
    if fields is None:
        fields = list(rows[0])
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def configure_style():
    plt.rcParams.update({
        "figure.facecolor": "white", "axes.facecolor": "white",
        "axes.edgecolor": "#9dadb7", "axes.labelcolor": COLORS["ink"],
        "text.color": COLORS["ink"], "xtick.color": COLORS["ink"], "ytick.color": COLORS["ink"],
        "axes.spines.top": False, "axes.spines.right": False, "axes.titleweight": "bold",
        "axes.titlesize": 10, "axes.labelsize": 9, "font.family": "DejaVu Sans",
        "font.size": 9, "legend.frameon": False, "pdf.fonttype": 42,
    })


def save_plot(figure, name, output):
    png = output / "thesis_png" / (name + ".png")
    pdf = output / "thesis_pdf" / (name + ".pdf")
    figure.savefig(png, dpi=240, facecolor="white", metadata={"Software": "Matplotlib"})
    figure.savefig(pdf, facecolor="white", metadata={"CreationDate": None, "ModDate": None})
    plt.close(figure)
    return png, pdf


def highlight_windows(axes, time, stable):
    if len(time) < 2:
        return
    padded = np.r_[False, stable, False]
    begins = np.flatnonzero(~padded[:-1] & padded[1:])
    ends = np.flatnonzero(padded[:-1] & ~padded[1:])
    for ax in axes:
        for start, end in zip(begins, ends):
            if end == start + 1:
                ax.axvline(time[start], color=COLORS["pale_green"], linewidth=1.6)
            else:
                ax.axvspan(time[start], time[end - 1], color=COLORS["pale_green"], linewidth=0, alpha=.75, zorder=-1)


def timeline(data, receipt, output):
    def values(key):
        return np.array([row[key] if row[key] is not None else np.nan for row in data])

    time = values("simulated_seconds") * 1000
    stable = values("stable_sample")
    figure, axes = plt.subplots(5, 1, sharex=True, figsize=(8.0, 8.8), layout="constrained")
    figure.suptitle("Carton settling on the finite worktop", x=.12, ha="left", fontsize=15, fontweight="bold")
    lines = [
        ("height_difference_from_first_record_um", 1, "Center height Δ (µm)", COLORS["blue"]),
        ("support_force_up_n", 1, "Upward force (N)", COLORS["green"]),
        ("linear_speed_m_s", 1000, "Linear speed (mm/s)", COLORS["orange"]),
        ("angular_speed_rad_s", 1000, "Angular speed (mrad/s)", COLORS["purple"]),
    ]
    for ax, (key, scale, label, color) in zip(axes, lines):
        y = scale * values(key)
        ax.plot(time, y, color=color, lw=1.75, marker="o" if len(time) == 1 else None)
        ax.set_ylabel(label)
        ax.grid(axis="y", color=COLORS["grid"], lw=.7)
        if np.isnan(y).all():
            ax.text(.5, .45, "No measured value in this trace", transform=ax.transAxes, ha="center")
    active = values("active_support_contact_count")
    issued = values("support_contact_count")
    axes[-1].step(time, active, where="post", lw=1.55, color=COLORS["blue"], label="Active")
    if np.any(issued != active):
        axes[-1].step(time, issued, where="post", lw=1.2, color=COLORS["orange"],
                      ls="--", label="All scheduled")
        axes[-1].legend(loc="upper right")
    if len(time) == 1:
        axes[-1].scatter(time, active, color=COLORS["blue"], s=20)
    axes[-1].set_ylabel("Contact count")
    axes[-1].set_xlabel("Actual MuJoCo simulation time (ms) · green shading marks stable samples")
    axes[-1].yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    highlight_windows(axes, time, stable)
    load_n = receipt.get("load_n")
    if type(load_n) in (float, int) and math.isfinite(load_n) and load_n > 0:
        axes[1].axhline(load_n, lw=.9, ls="--", color=COLORS["ink"], label="Carton weight (scene model)")
        axes[1].legend(loc="upper right", fontsize=7)
    step_times = dict(zip(values("step"), time))
    first = receipt.get("stable_window_step_start")
    last = receipt.get("stable_window_step_end")
    if receipt.get("passed") is True and first in step_times and last in step_times:
        for ax in axes:
            for bound in (first, last):
                ax.axvline(step_times[bound], lw=.8, ls=":", color=COLORS["green"])
        axes[0].set_title(f"Qualified stable window from step {first} to {last}", loc="left", fontsize=8)
    elif receipt.get("guard_failure"):
        reason = str(receipt["guard_failure"]).replace("SETTLING_", "", 1).replace("_", " ").lower()
        axes[0].set_title(f"Stopped at {time[-1]:.3g} ms · {reason}", loc="left", fontsize=8)
    return save_plot(figure, "SETTLE-01_settling_trace", output)


CONTACT_COLUMNS = [
    "snapshot", "step", "simulated_seconds", "contact_index", "active", "efc_address", "body1", "body2",
    "x_m", "y_m", "z_m", "normal_source", "normal_x", "normal_y", "normal_z", "signed_distance_m",
    "normal_force_n",
]


def contact_rows(rows):
    populated = [row for row in rows if any(c["active"] for c in row["support_contacts"])]
    prefix = "active"
    if not populated:
        populated = [row for row in rows if row["support_contacts"]]
        prefix = "scheduled"
    if not populated:
        return []
    stable = [row for row in populated if row["stable_sample"]]
    snapshots = [("first_" + prefix, populated[0])]
    if populated[-1]["step"] != populated[0]["step"]:
        snapshots.append(("last_" + prefix, populated[-1]))
    if stable and stable[-1]["step"] != populated[-1]["step"]:
        snapshots.insert(1, ("last_stable_contact", stable[-1]))
    result = []
    for kind, state in snapshots:
        for i, contact in enumerate(state["support_contacts"]):
            if not isinstance(contact, dict):
                continue
            pos = first_value(contact, ("position_m", "point_m", "contact_pos_m", "pos_m"))
            normal_key = next((key for key in ("normal_world", "normal_world_xyz", "normal_contact_frame", "normal")
                               if contact.get(key) is not None), None)
            normal = contact.get(normal_key) if normal_key else None
            result.append(dict(snapshot=kind, step=state["step"], simulated_seconds=state["simulated_seconds"],
                contact_index=i, active=contact["active"], efc_address=contact["efc_address"],
                body1=contact.get("body1"), body2=contact.get("body2"), normal_source=normal_key,
                **dict(zip(("x_m", "y_m", "z_m"), vector(pos) if pos is not None else [None] * 3)),
                **dict(zip(("normal_x", "normal_y", "normal_z"), vector(normal) if normal is not None else [None] * 3)),
                signed_distance_m=first_value(contact, ("distance_m", "dist_m", "signed_distance_m")),
                normal_force_n=contact.get("normal_force_n")))
    return result


def contacts_plot(points, output):
    if not points:
        return ()
    locations_available = any(row["x_m"] is not None for row in points)
    figure, axes = plt.subplots(1, 2, figsize=(9.0, 4.3), layout="constrained")
    figure.suptitle("Scheduled carton–worktop contact geometry", x=.06, ha="left",
                    fontsize=14, fontweight="bold")
    styles = [
        ("first_active", "First active support", "o", COLORS["blue"]),
        ("first_scheduled", "First scheduled support", "o", COLORS["blue"]),
        ("last_stable_contact", "Last stable contact", "^", COLORS["green"]),
        ("last_active", "Last active support", "s", COLORS["orange"]),
        ("last_scheduled", "Last scheduled support", "s", COLORS["orange"]),
    ]
    ax, depth_ax = axes
    for snapshot, label, marker, color in styles:
        subset = [v for v in points if v["snapshot"] == snapshot]
        if not subset:
            continue
        label += f" · step {subset[0]['step']}"
        if locations_available:
            located = [v for v in subset if v["x_m"] is not None]
            ax.scatter([v["x_m"]*1000 for v in located], [v["y_m"]*1000 for v in located],
                       label=label, marker=marker, facecolor="none", edgecolor=color, linewidth=1.45, s=49)
        else:
            normal = [v for v in subset if v["normal_z"] is not None]
            ax.scatter([v["contact_index"]+1 for v in normal], [v["normal_z"] for v in normal],
                       label=label, marker=marker, facecolor="none", edgecolor=color, linewidth=1.45, s=49)
        valid = [v for v in subset if v["signed_distance_m"] is not None]
        depth_ax.scatter([v["contact_index"]+1 for v in valid], [v["signed_distance_m"]*1e6 for v in valid],
                         marker=marker, facecolor="none", edgecolor=color, linewidth=1.45, s=49)
    if locations_available:
        ax.set(xlabel="World x (mm)", ylabel="World y (mm)", aspect="equal")
    else:
        ax.set(xlabel="Contact index within snapshot", ylabel="Archived world normal · z component")
        ax.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    ax.legend(loc="best", fontsize=7)
    depth_ax.axhline(0, color=COLORS["grid"], lw=.9)
    depth_ax.set(xlabel="Contact index within snapshot", ylabel="Signed contact distance (µm)")
    depth_ax.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    for axis in axes:
        axis.grid(axis="y", color=COLORS["grid"], lw=.7)
    return save_plot(figure, "SETTLE-01_support_contact_geometry", output)


def guard_rows(entries):
    result = []
    for label, path, worker_path in entries:
        summary = load(path)
        worker = load(worker_path) if worker_path else summary
        contacts = worker.get("contacts")
        qpos = worker.get("initial_qpos")
        support = [c for c in contacts if c["target_support"]] if contacts is not None else []
        depths = [c["distance_m"] for c in support]
        position = summary.get("reconstructed_target_pos_m")
        reason = worker.get("reason") if "reason" in worker else summary.get("original_guard_reason")
        if "initial_qpos" in worker:
            original_passed = worker["passed"]
        elif "original_guard_passed" in summary:
            original_passed = summary["original_guard_passed"]
        else:
            original_passed = False if reason else True if summary["passed"] else None
        result.append(dict(
            scenario=label, passed=summary["passed"], original_guard_passed=original_passed, guard_reason=reason,
            original_contact_subguard_reason=summary.get("original_contact_subguard_reason"),
            state_preserved=summary.get("state_preserved"),
            source_step=first_value(summary, ("source_step", "source_physical_step", "settled_step")),
            qpos_world_target_z_m=qpos[10] if qpos is not None else (position[2] if position is not None else None),
            source_contact_count=len(support) if contacts is not None else summary.get("reconstructed_support_contact_count"),
            minimum_signed_distance_m=min(depths) if depths else summary.get("min_target_support_distance_m"),
            maximum_signed_distance_m=max(depths) if depths else None,
            reconstructed_support_positive_n=summary.get("reconstructed_support_positive_n"),
            original_qvel_all_zero=summary.get("original_qvel_all_zero"),
            original_joint_to_ctrl_exact=summary.get("original_joint_to_ctrl_exact"),
            original_support_penetration_criterion_would_reject=summary.get(
                "original_support_penetration_criterion_would_reject"),
            original_worker_steps=worker.get("mj_step_calls"), model_sha256=worker.get("model_sha256"),
        ))
    return result


def restore_plot(data, output):
    figure, axes = plt.subplots(1, 2, figsize=(9.3, 4.3), layout="constrained")
    restored = any(v["scenario"] == "Restored state" for v in data)
    title = "Original worker · zero-step guard checks" if restored else "Archived initial guard · no reconstructed-state receipt"
    figure.suptitle(title, x=.05, ha="left",
                    fontsize=14, fontweight="bold")
    labels = [row["scenario"] for row in data]
    positions = list(range(len(labels)))
    colors_by_status = {True: COLORS["green"], False: COLORS["red"], None: COLORS["ink"]}
    colors = [colors_by_status[row["original_guard_passed"]] for row in data]
    z, count = axes
    if all(v["qpos_world_target_z_m"] is not None for v in data):
        z.scatter(positions, [v["qpos_world_target_z_m"]*1e3 for v in data], c=colors, s=45)
        z.set(ylabel="Carton center coordinate z (mm)")
        z.ticklabel_format(axis="y", useOffset=False)
    else:
        z.set_axis_off()
        z.text(.04, .89, "Reconstruction evidence", fontsize=10, fontweight="bold", transform=z.transAxes)
        for i, row in enumerate(data):
            preserved = row["state_preserved"]
            force = row["reconstructed_support_positive_n"]
            status = "Yes" if preserved is True else "No" if preserved is False else "Unrecorded"
            detail = f"\nState preserved  {status}" if row["scenario"] == "Restored state" else ""
            if force is not None:
                detail += f"\nRecomputed support  {force:.5g} N"
            if row["source_step"] is not None:
                detail += f"\nSettling source step  {row['source_step']}"
            if row["guard_reason"]:
                reason = str(row["guard_reason"]).replace("RESEARCH_CARTON_", "").replace("_", " ").lower()
                detail += f"\n{reason.capitalize()}"
            z.text(.04, .72-i*.33, f"{row['scenario']}{detail}", transform=z.transAxes, va="top")
    has_counts = all(v["source_contact_count"] is not None for v in data)
    if has_counts:
        count.bar(positions, [v["source_contact_count"] for v in data], color=colors, width=.55, alpha=.78)
        count.scatter(positions, [v["source_contact_count"] for v in data], c=colors, s=25,
                      zorder=3, clip_on=False)
        count.set(ylabel="Scheduled carton–worktop contacts",
                  ylim=(0, max(1., max(v["source_contact_count"] for v in data) + .65)))
        count.yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    else:
        count.set(ylim=(-1.30, 1.45), ylabel="Original guard accepted")
        count.set_yticks([-1, 0, 1], ["Unrecorded", "No", "Yes"])
        outcome_level = {False: 0, True: 1, None: -1}
        count.scatter(positions, [outcome_level[v["original_guard_passed"]] for v in data], c=colors, s=48)
    for i, row in enumerate(data):
        status = row["original_guard_passed"]
        label = {True: "PASS", False: "REJECTED", None: "UNRECORDED"}[status]
        level = row["source_contact_count"] if has_counts else outcome_level[status]
        count.annotate(label, xy=(i, level), xytext=(0, 6),
                       textcoords="offset points", ha="center", color=colors[i], fontsize=8)
    for ax in axes:
        ax.set_xticks(positions, labels, fontsize=8)
        ax.grid(axis="y", color=COLORS["grid"], lw=.7)
        ax.margins(y=.2)
    return save_plot(figure, "SETTLE-01_original_guard_reconstruction", output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", required=True, type=Path)
    parser.add_argument("--steps", required=True, type=Path)
    parser.add_argument("--settle-receipt", type=Path)
    parser.add_argument("--baseline-guard", type=Path)
    parser.add_argument("--restore-guard", type=Path)
    parser.add_argument("--restore-worker-receipt", type=Path)
    args = parser.parse_args()
    release = args.release.resolve(strict=True)
    output = release / "figures"
    numerical = output / "numerical_sources"
    for path in (output / "thesis_png", output / "thesis_pdf", numerical):
        path.mkdir(parents=True, exist_ok=True)
    configure_style()
    raw, steps = read_steps(args.steps)
    receipt = load(args.settle_receipt) if args.settle_receipt else {}
    artifacts = []
    sources = [args.steps] + ([args.settle_receipt] if args.settle_receipt else [])
    if receipt.get("policy"):
        policy_ref = receipt["policy"]
        policy_path = release / policy_ref["path"]
        if reference(policy_path, release)["sha256"] != policy_ref["sha256"]:
            raise ValueError("Frozen settling policy does not match its receipt")
        sources.append(policy_path)

    def add(figure_paths, numeric_path, inputs, scope):
        artifacts.append(dict(
            products=[reference(p, release) for p in figure_paths],
            numeric_source=reference(numeric_path, release),
            raw_sources=[reference(p, release) for p in inputs], scope=scope,
        ))

    data = numerical / "SETTLE-01_settling_trace.csv"
    write_csv(data, steps)
    add(timeline(steps, receipt, output), data, sources, "actual physical steps; no interpolation")

    points = contact_rows(raw)
    contact_products = contacts_plot(points, output)
    if contact_products:
        data = numerical / "SETTLE-01_support_contact_geometry.csv"
        write_csv(data, points, CONTACT_COLUMNS)
        add(contact_products, data, sources, "first, last and where distinct last stable support contact geometry")

    guards = []
    if args.baseline_guard:
        guards.append(("Frozen initial state", args.baseline_guard, None))
    if args.restore_guard:
        raw_worker = args.restore_worker_receipt
        if raw_worker is None:
            candidate = args.restore_guard.with_name("research_carton_initial.json")
            raw_worker = candidate if candidate.is_file() else None
        guards.append(("Restored state", args.restore_guard, raw_worker))
    if guards:
        restore = guard_rows(guards)
        data = numerical / "SETTLE-01_original_guard_reconstruction.csv"
        write_csv(data, restore)
        add(restore_plot(restore, output), data, [path for _, summary, worker in guards
                                                 for path in (summary, worker) if path],
            "independent zero-step original worker receipts")

    manifest = dict(script=reference(Path(__file__), release), figures=artifacts,
                    figure_generation_mj_step_calls=0,
                    reconstruction_receipt_available=args.restore_guard is not None,
                    support_contact_geometry_plot_available=bool(contact_products))
    (output / "figure_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
