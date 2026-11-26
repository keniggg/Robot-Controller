"""Bind copied execution bytes to the accepted source r1562 record."""
import argparse
from pathlib import Path
import shutil

from setup_reuse import CURRENT_CLOCK, WORKTREE, mount_info, read, sha, verify, write

ACCEPTED = CURRENT_CLOCK / "source_manifest_r1562.json"
OVERRIDES = frozenset({"a_physics_run.py", "a_physics_worker.py", "production_sensor_graph.py", "planning_diagnostics.py"})
GITHUB_COMMIT = "e56551aedf0509160abf646f964e7086b525f543"


def bind(root, inputs):
    mount_info(root)
    lineage = read(root / "audit/source_copy_lineage.json")
    copied = read(root / "audit/copied_source_manifest.json")
    archived = read(ACCEPTED)["canonical_source_sha256"]
    guarded = copied["canonical_source_sha256"]
    changed = {}
    for origin, record in lineage.items():
        path = Path(origin)
        if origin not in archived or record["sha256"] == archived[origin]:
            continue
        if path.parent != WORKTREE / "simulation_validation" or path.name not in OVERRIDES:
            raise RuntimeError("Undocumented difference from source r1562: " + origin)
        incoming = inputs / path.name
        chair = Path(record["copy"])
        verify(incoming, archived[origin])
        verify(chair, record["sha256"])
        current = root / "source_snapshot/live_delta" / path.name
        current.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(chair, current)
        shutil.copyfile(incoming, chair)
        verify(chair, archived[origin])
        guarded[str(chair)] = archived[origin]
        changed[path.name] = {
            "relative_source_path": str(path.relative_to(WORKTREE)),
            "current_archive": str(current), "current_sha256": record["sha256"],
            "accepted_sha256": archived[origin], "github_ref": GITHUB_COMMIT,
            "github_path": ("provenance/accepted_completion_r1562/source_overrides/" if path.name == "planning_diagnostics.py"
                            else "code/protocol-v3-upgrade/") + str(path.relative_to(WORKTREE)),
        }
    if set(changed) != OVERRIDES:
        raise RuntimeError("Expected exact source recovery set differed")
    matched = {p: guarded[record["copy"]] for p, record in lineage.items() if p in archived}
    if not all(value == archived[path] for path, value in matched.items()):
        raise RuntimeError("Recovered source identity differs")
    out = root / "audit/execution_source_manifest.json"
    write(out, {
        **copied, "canonical_source_sha256": guarded, "accepted_archival_source_number": 1562,
        "source_manifest_path": str(ACCEPTED), "source_manifest_sha256": sha(ACCEPTED),
        "shared_selected_files_exact": len(matched), "declared_overrides": changed,
        "selective_copy_not_full_1583_platform": True,
    })
    print(f"{len(matched)} copied shared sources exact to r1562 after 4 verified restorations")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--accepted-files", type=Path, required=True)
    args = parser.parse_args()
    bind(args.root, args.accepted_files)
