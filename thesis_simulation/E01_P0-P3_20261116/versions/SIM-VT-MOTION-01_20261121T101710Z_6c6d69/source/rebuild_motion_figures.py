"""Independently rebuild and digest all Motion 01 science figures."""
import argparse
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
from tempfile import TemporaryDirectory

from make_motion_figures import sha


def check(root):
    figures = root/"figures"
    tmpdir = root/"logs/tmp"
    source = root/"source/make_motion_figures.py"
    with TemporaryDirectory(prefix="motion_figure_rebuild_", dir=tmpdir) as run:
        env = os.environ.copy()
        env["MPLCONFIGDIR"] = str(root/"logs/cache/matplotlib_motion")
        env["TMPDIR"] = str(tmpdir)
        rebuilt = Path(run)/"figures"
        cmd = [sys.executable, "-B", str(source), "--root", str(root), "--output", str(rebuilt)]
        run = subprocess.run(cmd, cwd=root, env=env, text=True, check=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        with (root/"logs/motion_figure_rebuild.log").open("x", encoding="utf-8") as log:
            log.write(run.stdout)
        prior={p.relative_to(figures).as_posix():sha(p) for p in figures.rglob("*") if p.is_file()}
        after={p.relative_to(rebuilt).as_posix():sha(p) for p in rebuilt.rglob("*") if p.is_file()}
        if prior != after or len(prior) != 13:
            raise ValueError({"missing":sorted(prior.keys()-after.keys()),
                              "extra":sorted(after.keys()-prior.keys()),
                              "digest_mismatch":[p for p in prior.keys()&after.keys() if prior[p]!=after[p]]})
        receipt={"status":"PASS", "scope":"independent figure generation process with exact digests in the same frozen environment",
                 "figure_count":4, "matching_files":len(prior), "files":prior, "python":platform.python_version(),
                 "new_mujoco_steps":0,"new_rgbd_renders":0,"new_yolo_inference":0}
        with (root/"audit/figure_rebuild.json").open("x", encoding="utf-8") as handle:
            json.dump(receipt,handle,indent=2,ensure_ascii=False)
            handle.write("\n")
        print(f"PASS {len(prior)} exact files across four figure groups")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    check(cli.parse_args().root.resolve(strict=True))
