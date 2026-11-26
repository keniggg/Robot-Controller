"""Build and check this version's evidence index without running any physics."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
PARENT = VERSIONS / "SIM-VT-SETTLE-01_20261119T104528Z_adc61f"
FIXTURE = VERSIONS / "SIM-VT-FIXTURE-02_20261119T095348Z_f41a80"
REUSE = VERSIONS / "SIM-REUSE-01_20261119T012026Z_3b8ebc"


def sha(p):
    digest = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def dump(p, value):
    p.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def sealed_paths(base, names):
    seals = {}
    for line in (base / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split(maxsplit=1)
        name = name[1:] if name.startswith("*") else name
        seals[name[2:] if name.startswith("./") else name] = digest
    entries = []
    for name in names:
        path = base / name
        actual = sha(path)
        if actual != seals[name]:
            raise ValueError(f"Changed sealed evidence: {path}")
        entries.append({"path": str(path), "sha256": actual, "verified_against": str(base / "SHA256SUMS")})
    return entries


def main(root):
    def read(name):
        return json.loads((root / name).read_text(encoding="utf-8"))

    receipt = read("runs/execution_receipt.json")
    acceptance = read("evaluation/acceptance.json")
    parent = read("audit/SETTLE-02_parent_trace_verification.json")
    assert parent["archived_steps"] == 17 and parent["parent_receipts"] == 78
    assert receipt["stopped_before"] == "P4" and not receipt["runtime_launched"]
    assert all(not v for k, v in receipt.items() if k.startswith("new_"))
    assert len(acceptance) == 11
    assert acceptance["PHYSICAL_SETTLING"]["status"] == "BLOCKED"

    merged = [*read("audit/SETTLE-02_parent_figure_entries.json"),
              *read("audit/SETTLE-02_execution_figure_entries.json")]
    for i, figure in enumerate(merged, 1):
        figure["number"] = i
        figure["rebuild"] = ("python3 -B source/audit_parent_17steps.py --parent " + str(PARENT) + " --output SCRATCH"
                             if i <= 3 else "python3 -B source/plot_execution_scope.py --root . --output SCRATCH")
        for entry in [*figure["source"], *figure["outputs"], *figure["numerical_source"], figure["generator"]]:
            if sha(root / entry["path"]) != entry["sha256"]:
                raise ValueError(f"Figure lineage mismatch: {entry['path']}")
    dump(root / "figure_manifest.json", {"version": receipt["version_id"], "figures": merged})

    worker = "source/worktree/simulation_validation/"
    reuse_src = "source_snapshot/.worktrees/protocol-v3-upgrade/simulation_validation/"
    parent_entries = sealed_paths(PARENT, [
        *(str(Path(r["path"]).relative_to(PARENT)) for r in parent["sources"]),
        "settling/preparation/unqualified_last_state.json",
        worker + "a_physics_worker.py", "audit/execution_source_manifest.json", "audit/fixture_identity.json",
    ])
    fixture_entries = sealed_paths(FIXTURE, [
        "configs/scene.json","configs/initial_scene.json","configs/fixed_fixture_contract.json",
        "plans/native_stationary/results.json","plans/native_stationary/native/queries.jsonl",
        "source/fixed_fixture_expected.hpp",
        "source/moveit_native_core_fixture.cpp","source/worktree/simulation_validation/research_fixed_fixture.py",
        worker + "research_carton_scene.py", "models/fixture_scene/model.xml",
    ])
    reused_imports = ("a_dynamic_model","a_model_semantics","evidence","trajectory_component")
    reuse_entries = sealed_paths(REUSE, [reuse_src + k + ".py" for k in (*reused_imports, "motion_stage_component")])
    original_imports = []
    anchors = [*reuse_entries[:4], next(x for x in fixture_entries if x["path"].endswith("research_carton_scene.py"))]
    for key, anchor in zip((*reused_imports, "research_carton_scene"), anchors):
        local_copy = PARENT / (worker + key + ".py")
        if sha(local_copy) != anchor["sha256"]:
            raise ValueError(f"Inherited source differs: {local_copy}")
        original_imports.append(dict(path=str(local_copy), sha256=anchor["sha256"],
                                     identical_to=anchor["path"], verified_against=anchor["verified_against"]))
    sources = parent_entries + fixture_entries + reuse_entries + original_imports
    dump(root / "audit/source_hashes.json", {
        "read_only": True, "files": sources,
        "parent_manifest": {"path": str(PARENT / "SHA256SUMS"), "sha256": sha(PARENT / "SHA256SUMS")},
        "engine_reference": {"release": "3.2.3","url": "https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_box.c"},
    })

    writer_path = root / "data_lineage.csv"
    with writer_path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(("artifact","artifact_sha256","input","input_sha256","generator","generator_sha256","scope"))
        for figure in merged:
            g = figure["generator"]
            for src in figure["source"] + figure["numerical_source"]:
                for artifact in figure["outputs"]:
                    w.writerow((artifact["path"],artifact["sha256"],src["path"],src["sha256"],
                                g["path"],g["sha256"],figure["scope"]))
        extra = [
            ("evaluation/SETTLE-02_parent_guard_events.json", "source/audit_parent_17steps.py", parent_entries[:8], "archived physical analysis"),
            ("evaluation/SETTLE-02_parent_robot_states.json", "source/audit_parent_17steps.py", parent_entries[:8], "archived physical analysis"),
            ("tests/software_guard_test_log.txt", "tests/test_original_carton_guard.py", original_imports, "synthetic software fixtures"),
            ("tests/software_guard_test_log.txt", "tests/test_staged_settling_guard.py",
             [{"path":"source/staged_settling_guard.py","sha256":sha(root / "source/staged_settling_guard.py")}], "synthetic software fixtures"),
            ("settling/preparation_admission.json", "", [{"path":"configs/staged_settling_protocol.json","sha256":sha(root / "configs/staged_settling_protocol.json")}], "stop before launch"),
        ]
        for artifact, gen, entries, scope in extra:
            for src in entries:
                w.writerow((artifact,sha(root / artifact),src["path"],src["sha256"],gen,
                            sha(root / gen) if gen else "",scope))

    dump(root / "experiment_manifest.json", {
        "version": receipt["version_id"],"status": receipt["status"],
        "scope": "sealed historical forensics and constructed software regression only",
        "parent":parent["parent"],"parent_archive_files_verified":parent["parent_receipts"],
        "archived_physics_steps": 17, "new_physics_steps":receipt["new_physics_steps"],
        "runtime_receipt":"runs/execution_receipt.json","phased_policy":"configs/staged_settling_protocol.json",
        "acceptance":"evaluation/acceptance.json","sources":"audit/source_hashes.json",
        "figures":"figure_manifest.json","lineage":"data_lineage.csv",
        "checksums":"SHA256SUMS",
        "software_regression": {"passed":23,"total":23,"staged":17,"original":6,"log":"tests/software_guard_test_log.txt"},
        "reports": sorted(p.relative_to(root).as_posix() for p in (root / "reports").glob("*.md")),
        "online_trials": {"settling":0,"static_hold":0,"T1_T6":0,"hardware":0},
        "formal_M0_M6": "HOLD", "C0_C4": "NOT_RUN",
    })
    checksum = root / "SHA256SUMS"
    rows = [(p.relative_to(root).as_posix(), sha(p)) for p in sorted(root.rglob("*"))
            if p.is_file() and p != checksum]
    checksum.write_text("".join(f"{digest}  {name}\n" for name, digest in rows), encoding="utf-8")
    print(f"Sealed {len(rows)} files including {len(merged)} figure pairs; {len(sources)} external files checked.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path("."))
    main(parser.parse_args().root.resolve())
