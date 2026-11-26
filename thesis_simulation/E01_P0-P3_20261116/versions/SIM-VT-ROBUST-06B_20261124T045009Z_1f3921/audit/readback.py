"""Read sealed numerical results and their primary inputs without instantiating any simulator."""
import csv
import hashlib
import re
import sys
from pathlib import Path

import numpy as np

from sources import ROOT, V, VERS, indices, j, save, sha


def table(name):
    with (ROOT / name).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def check_map(mapping):
    for name, expected in mapping.items():
        path = Path(name)
        assert sha(path if path.is_absolute() else ROOT / path) == expected, name


def verify():
    binding = j(ROOT / "local_geometry_binding/binding.json")
    parent = VERS / V["a"]
    manifest = indices("a")
    assert sha(parent / "SHA256SUMS") == binding["predecessor_manifest"]
    check_map({str(parent / name): value for name, value in manifest.items()})
    sources = table("audit/parent_sources.csv")
    for row in sources:
        assert sha(row["source"]) == row["sha256"]
        assert sha(VERS / row["version"] / "SHA256SUMS") == row["manifest_hash"]
    archived = table("audit/handoff_input_sources.csv")
    for row in archived:
        assert sha(row["original"]) == sha(ROOT / row["portable"]) == row["sha256"]
    assets = ROOT / "audit/frozen_inputs/prep/models/stop_bench/assets"
    check_map({str(assets / name): value for name, value in binding["mesh_sha256"].items()})
    assert len(manifest) == binding["parent_files_read_back"] and len(binding["mesh_sha256"]) == 10
    source_id = j(ROOT / "native_discrete_model/upstream_identity.json")
    for row in source_id["files"]:
        path = ROOT / "native_discrete_model/upstream_3.2.3" / row["name"]
        data = path.read_bytes()
        assert sha(path) == row["sha256"] and len(data) == row["bytes"]
        assert hashlib.sha1(b"blob " + str(len(data)).encode() + b"\x00" + data).hexdigest() == row["git_blob"]
    receipt = j(ROOT / "initial_state_identity/readback/receipt.json")
    with np.load(ROOT / "initial_state_identity/readback/full_states.npz", allow_pickle=False) as vectors:
        for source, actual, expected in (
            ("bench_source", "bench_live", receipt["bench_restored_state_hash"]),
            ("historical_source", "historical_live", receipt["historical_146_source_hash"]),
            ("bench_live", "bench_live_after_diagnostics", receipt["bench_source_hash"]),
        ):
            assert vectors[source].dtype == vectors[actual].dtype == np.dtype("<f8")
            assert vectors[source].tobytes() == vectors[actual].tobytes()
            assert hashlib.sha256(vectors[source].tobytes()).hexdigest() == expected
        changed = np.flatnonzero(vectors["bench_live"].view(np.uint64) != vectors["bench_scratch_after_forward"].view(np.uint64))
        assert list(changed) == receipt["bench_scratch_changed_slots"] == list(range(17,25))
    complete = j(ROOT / "stop_reachable_sets/combined_certificate.json")
    check_map(complete["proof_files"])
    final = j(ROOT / "discrete_energy_defect/route_A_final.json")
    check_map(final["evidence_sha256"])
    assert final["first_shared_native_edge_defect_J"][1] < 0 < final["counterexample_to_boxwide_unconditional_monotonicity_J"][0]
    assert final["counterexample_from_frozen_initial"] == "UNKNOWN"
    assert final["cumulative_positive_defect_until_verified_hold_end_upper_J"] is None
    prefix = table("interval_transition/stop_prefix_coverage.csv")
    assert {int(row["stop_after_accepted_reference"]) for row in prefix} == set(range(247))
    assert len(prefix) == complete["finite_timing_combinations"] == 493
    assert all(row["full_stop_from_this_prefix"] == "UNPROVEN" for row in prefix)
    assert complete["complete_prefixes"] == 0 and complete["first_unresolved_native_transition"] == [1,2]
    tests = j(ROOT / "tests/result.json")
    assert tests["new_asserted_cases"] == tests["passed"] == len(table("tests/06B故障与正对照.csv")) == 29
    gates = table("admission/准入矩阵.csv")
    decision = j(ROOT / "admission/decision.json")
    budget = j(ROOT / "admission/首次积分预算.json")
    assert len(set(row["id"] for row in gates)) == len(gates) == 15
    assert decision["gate_counts"] == {key:sum(row["status"] == key for row in gates) for key in ("PASS","PARTIAL","BLOCKED")}
    assert [row["id"] for row in gates if row["status"] == "BLOCKED"] == ["C","N"]
    assert all(value == 0 for value in decision["actual_counts"].values())
    assert budget["permitted_native_steps"] == budget["permitted_simulation_seconds"] == 0 and decision["M0_M6"] == "HOLD"
    charts = j(ROOT / "figures/figure_manifest.json")
    for entry in charts:
        check_map(entry["sha256"])
        chart = entry["id"]
        data = j(ROOT / f"figures/numerical_sources/{chart}.json")
        check_map(data["upstream_sha256"])
        assert (ROOT / f"figures/thesis_png/{chart}.png").read_bytes().startswith(b"\x89PNG")
        assert (ROOT / f"figures/thesis_pdf/{chart}.pdf").read_bytes().startswith(b"%PDF-")
    reports = sorted((ROOT / "reports").glob("*.md")) + sorted((ROOT / "thesis_summary").glob("*.md"))
    links = []
    for path in reports:
        for link in re.findall(r"\[[^\]]+\]\(([^)]+)\)", path.read_text(encoding="utf-8")):
            if "://" not in link:
                assert (path.parent / link.split("#")[0]).exists(), (path, link)
                links.append(link)
    return dict(result="PASS", parent_files=len(manifest), direct_sources=len(sources), portable_inputs=len(archived),
        raw_meshes=len(binding["mesh_sha256"]), pinned_engine_files=len(source_id["files"]), independent_vector_lengths=[108,146],
        figures_with_source_and_output_sha256=len(charts), report_links_checked=len(links),
        checked_prefix_timing_rows=len(prefix), checked_cases=tests["passed"], positive_motion_budget=False)


if __name__ == "__main__":
    result = verify()
    if "--archive" in sys.argv:
        save("audit/final_readback.json", result)
        evidence = ["initial_state_identity/readback/receipt.json","native_discrete_model/upstream_identity.json",
            "soft_constraint_energy/whole_domain_storage.json","discrete_energy_defect/route_A_final.json",
            "interval_transition/interval_coverage.json","settling_bounds/settling_times.json","local_geometry_binding/binding.json",
            "stop_reachable_sets/combined_certificate.json","tests/result.json","admission/首次积分预算.json","admission/decision.json",
            "admission/准入矩阵.csv","thesis_summary/第一阶段证据汇总.md","figures/figure_manifest.json","audit/final_readback.json",
            "audit/parent_sources.csv","audit/handoff_input_sources.csv","audit/任务原文.txt","reports/SIM-VT-ROBUST-06B_总报告.md"]
        decision = j(ROOT / "admission/decision.json")
        save("experiment_manifest.json", dict(version=ROOT.name, parent_versions=V, acceptance=decision,
             proof_domain="原06A冻结局部台架和247行轨迹。全程停止可达集未证。",
             first_unproven_simulation_interval_s=[0.002,0.004], original_data_access="read only",
             primary_artifacts={name:sha(ROOT / name) for name in evidence}))
    print(result)
