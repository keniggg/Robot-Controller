"""Independently regenerate and compare all published region-recovery figure files."""
import argparse
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
from tempfile import TemporaryDirectory

from make_region_recovery_figures import sha


def main(root):
    tmpdir = root/"logs/tmp"
    source = root/"source/make_region_recovery_figures.py"
    figures = root/"figures"
    with TemporaryDirectory(prefix="region_figure_rebuild_", dir=tmpdir) as directory:
        env = os.environ.copy()
        env.update(MPLCONFIGDIR=str(root/"logs/cache/matplotlib_region"), TMPDIR=str(tmpdir),
                   PYTHONDONTWRITEBYTECODE="1")
        reconstructed = Path(directory)/"figures"
        cmd = [sys.executable,"-B",str(source),"--root",str(root),"--output",str(reconstructed)]
        completed=subprocess.run(cmd,cwd=root,text=True,env=env,stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT)
        with (root/"logs/region_figure_rebuild.log").open("x",encoding="utf-8") as stream:
            stream.write(completed.stdout)
        completed.check_returncode()
        original={p.relative_to(figures).as_posix():sha(p) for p in sorted(figures.rglob("*")) if p.is_file()}
        repeat={p.relative_to(reconstructed).as_posix():sha(p) for p in sorted(reconstructed.rglob("*")) if p.is_file()}
        if original!=repeat or len(original)!=16:
            raise ValueError({"missing":sorted(original.keys()-repeat.keys()),
                              "extra":sorted(repeat.keys()-original.keys()),
                              "digest_mismatches":[name for name in sorted(original.keys()&repeat.keys())
                                                   if original[name]!=repeat[name]]})
        receipt={"status":"PASS","scope":"independent figure rebuild in the same frozen environment",
                 "figure_count":5,"matching_files":len(original),"files":original,
                 "python":platform.python_version(),"new_mujoco_steps":0,"new_rgbd_renders":0,
                 "new_yolo_inference":0}
        with (root/"audit/figure_rebuild.json").open("x",encoding="utf-8") as stream:
            json.dump(receipt,stream,ensure_ascii=False,indent=2)
            stream.write("\n")
        print(f"PASS {len(original)} exact files across five figure groups")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    main(cli.parse_args().root.resolve(strict=True))
