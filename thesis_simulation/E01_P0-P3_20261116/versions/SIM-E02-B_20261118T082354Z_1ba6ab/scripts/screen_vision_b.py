"""Bounded screen of the same frozen detector on guarded pilot wrist captures."""
import argparse
from pathlib import Path

import vision_e02b as vision


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--frame-index", type=Path, required=True)
    p.add_argument("--trial", required=True)
    args = p.parse_args()
    root = args.root.resolve(strict=True)
    index = args.frame_index.resolve(strict=True)
    if root not in index.parents or not args.trial.startswith("p_") or not args.trial.replace("_", "").isalnum():
        p.error("screen requires a recorded guarded pilot in the same independent root")
    vision.check_root(root)
    vision.configure_runtime(root, args.trial + "_screen")
    old, _ = vision.source_perception(root)
    detector = old.FrozenDetector(root)
    rows, predictions, tracks, seal = vision.infer_trial(root, args.trial, index, old, detector)
    summary, _ = vision.post_audit(root, root, index, rows, predictions, tracks, old, args.trial, False, seal)
    print(summary)


if __name__ == "__main__":
    main()
