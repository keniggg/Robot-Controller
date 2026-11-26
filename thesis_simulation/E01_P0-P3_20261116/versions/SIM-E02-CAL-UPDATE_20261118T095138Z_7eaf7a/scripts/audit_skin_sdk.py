"""Read-only host source audit and archived 60-channel sum replay."""
import argparse
from collections import defaultdict
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import struct
import subprocess


REPO = Path("/home/zhuyupei/alicia_wa_full")
WORKTREE = REPO / ".worktrees/protocol-v3-upgrade"
SDK = "src/Electronic-Skin-ML"
ROS = "src/alicia_flexible_grasp_supervisor"
ASAR = Path("/opt/Synria Desk/resources/app.asar")
BACKEND = ASAR.parent / "synria_backend/synria_backend"
LOG = Path("/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log")
REGISTER_PROBE = LOG / "tactile_calibration_20261110T024423Z_e982fc/device_config_readonly.json"
ARCHIVE = LOG / "tactile_mask_restore_check_20261110T083204Z_7de252/frames.jsonl"
SCOPED_PATHS = {
    "README.md": "SDK source and protocol documentation",
    "tactile_sdk/protocol/constants.py": "serial and calibration configuration semantics",
    "tactile_sdk/protocol/modbus_rtu.py": "0x42 raw wire transport and uint16 pressure data parse",
    "tactile_sdk/api/pressure_api.py": "software tare and output",
    "tactile_sdk/api/config_api.py": "output unit mode, AD masking, and dynamic zero",
    "tactile_sdk/api/calibration_api.py": "firmware fit workflow host commands",
    "tactile_sdk/models.py": "single-side plain arithmetic sum and string format",
    "examples/05_demo_record_pressure.py": "standalone CSV output and console aggregate",
    "examples/10_demo_read_calibration.py": "selected channel calibration readback helper",
}
ROS_PATHS = {
    "launch/sensors.launch": "existing production SDK resolution",
    "config/tactile.yaml": "historical address association and sampling/filter settings",
    "src/alicia_flexible_grasp/tactile/tactile_sdk_wrapper.py": "production wrapper software offsets and output mode request",
    "src/alicia_flexible_grasp/tactile/tactile_filter.py": "optional production filtering and legacy reshape",
    "scripts/tactile_skin_node.py": "production publication and sum",
    "gui/widgets/tactile_widget.py": "production GUI mN aggregate",
    "scripts/tactile_calibration_node.py": "dedicated calibration readback and sum",
    "src/alicia_flexible_grasp/tactile/calibration_session.py": "dedicated exact 60-point finite array validation",
    "gui/widgets/tactile_calibration_widget.py": "dedicated GUI mode labels",
    "gui/widgets/tactile_array_view.py": "dedicated GUI 60-index relative layouts",
}
APP_BASE = "out/renderer/js/"
MODULES = ("chunk-tactile-BotJtjwj.js", "chunk-Index-DGNG1tcz.js", "chunk-Index-RqW6hQ7Q.js",
           "chunk-Index-CtdSaYkC.js", "index-i9fW7FyJ.js")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def inspect_asar():
    module_receipts = {}
    with ASAR.open("rb") as f:
        header = struct.unpack("<4I", f.read(16))
        require(header[0] == 4, "Unexpected Electron archive header")
        index = json.loads(f.read(header[3]))
        def member(name):
            record = index
            for key in name.split("/"):
                record = record["files"][key]
            f.seek(8 + header[1] + int(record["offset"]))
            return f.read(record["size"])
        package = json.loads(member("package.json"))
        parts = {name: member(APP_BASE + name) for name in MODULES}
    for name, contents in parts.items():
        module_receipts[APP_BASE + name] = dict(sha256=hashlib.sha256(contents).hexdigest(), bytes=len(contents))
    dashboard = parts["chunk-Index-DGNG1tcz.js"]
    labels = parts["index-i9fW7FyJ.js"]
    endpoints = parts["chunk-tactile-BotJtjwj.js"]
    checks = (
        b"reduce((c,i)=>c+Math.max(Number(i)||0,0),0)" in dashboard,
        b"total:ut(o.values)" in dashboard,
        b"total:ut(x)" in dashboard and b"flatMap(a=>e[a]||[])" in dashboard,
        b"pressure_value_type" in dashboard and b"dashboard.pressureMN" in dashboard and
        b"dashboard.pressureAD" in dashboard and b"Pressure (mN)" in labels and b"Pressure (AD)" in labels,
        b"/tactile/recording/replay" in endpoints and b"/tactile/recording/files" in endpoints,
        b"index:m-1" in dashboard,
    )
    require(all(checks) and package["version"] == "1.0.4", "Installed app evidence differs")
    return dict(archive_path=str(ASAR), archive_sha256=sha(ASAR), installed_version=package["version"],
                members=module_receipts, checked=("live values sum after nonnegative numeric conversion",
                    "replay flattened numeric row keys summed in the same unit", "output_type=1 mN vs AD label",
                    "display indexing n-1", "recording/replay routes only static"),
                backend_binary_path=str(BACKEND), backend_binary_sha256=sha(BACKEND),
                backend_raw_to_force_formula_verified=False, manufacturer_report_N_ui_provenance_verified=False)


def inspect_archives():
    config = json.loads(REGISTER_PROBE.read_text(encoding="utf-8"))
    require(config["read_only"] and not config["register_writes_performed"] and
            not config["software_zero_triggered"] and not config["calibration_curve_written"],
            "Unexpected recording permission flags")
    sides = {}
    for side, data in config["sides"].items():
        require(data["address"] == {"left":2,"right":1}[side], "Unexpected historical side address")
        good = {k: v["value"] for k, v in data["reads"].items() if v["ok"]}
        require(good["pressure_point_count"] == 60 and good["pressure_value_type"] == 1, "Unexpected historical mode")
        keep = ("device_info", "pressure_value_type", "ad_mask_value", "pressure_point_count", "sensor_point_area_mm2",
                "calibration_status", "selected_fitting_point_ad", "selected_fitting_point_pressure_mn")
        sides[side] = dict(address=data["address"], **{key:good[key] for key in keep})
    sums = defaultdict(list)
    row_count = 0
    with ARCHIVE.open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            row_count += 1
            for label, val in row["sides"].items():
                if not val["valid"]:
                    continue
                require(val["address"] == sides[label]["address"] and len(val["values"]) == 60,
                        "Historical side identity or 60-point framing mismatch")
                expected = sum(val["values"])
                require(expected == val["total"], "Historical total is not a same-unit sum")
                sums[label, val["address"], val["mode"], val["unit"]].append(expected)
    rows = [dict(side=key[0], address=key[1], mode=key[2], unit=key[3], valid_frames=len(values),
                 observed_sum_range=[min(values),max(values)], exact_replay=True) for key, values in sorted(sums.items())]
    require(row_count == 101 and sum(row["valid_frames"] for row in rows) == 161,"Unexpected historical replay support")
    return dict(register_source=str(REGISTER_PROBE),register_source_sha256=sha(REGISTER_PROBE),
                register_snapshot=sides, archive_source=str(ARCHIVE), archive_source_sha256=sha(ARCHIVE),
                archive_rows=row_count, checked_valid_side_frames=161, mode_support=rows,
                cross_mode_values_paired_at_same_input=False, claim_scope="host summing replay only")


def run(output):
    references = {}
    def add(path, role):
        references[str(path)] = dict(sha256=sha(path), role=role)
    for relative, role in SCOPED_PATHS.items():
        main, active = (root/SDK/relative for root in (REPO,WORKTREE))
        add(main, role)
        add(active, role)
        require(references[str(main)]["sha256"] == references[str(active)]["sha256"], "Sdk copies differ: "+relative)
    for relative, role in ROS_PATHS.items():
        add(WORKTREE/ROS/relative,role)
    doc = WORKTREE/"docs/operations/2026-11-05-tactile-calibration.md"
    add(doc, "relative layout, historic conditions and engineering restrictions")
    add(REPO/"calibration_results/tactile_20260710/drift_summary.yaml", "historical raw drift scope")
    add(REPO/"calibration_results/tactile_20260712/slip_summary.yaml", "historical low-load fixture caveat")
    source = [str(root) for root in (REPO,WORKTREE)]
    commits = {p:subprocess.check_output(["git","-C",p,"rev-parse","HEAD"],cwd=str(output.parent),text=True).strip() for p in source}
    extra = dict(
        accessed_utc=datetime.now(timezone.utc).isoformat(),
        repo_commits=commits, files=references, ui=inspect_asar(), archived_device_and_sum_replay=inspect_archives(),
        sources_public=["https://docs.sparklingrobo.com/docs/robo-camera/smart-skin/doc_01_t_piezo",
                        "https://docs.sparklingrobo.com/docs/robo-camera/smart-skin/products/piezoresistive",
                        "https://docs.sparklingrobo.com/docs/sparkling/electronic-skin"],
        trusted_software_scope=dict(decoded_byte_order="unsigned little-endian uint16",
                                    source_configuration_contract={"0":"ADC output (device-side handling documented)",
                                                                   "1":"device-reported calibrated mN"},
                                    physical_area_or_sdk_index_installation_verified=False,
                                    device_specific_full_calibration_available=False,
                                    usable_deployed_calibration=False))
    with output.open("x", encoding="utf-8") as f:
        json.dump(extra,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")
    print("PASS source audit and 161 archived same-unit side sums.",flush=True)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    run(p.parse_args().out.resolve())
