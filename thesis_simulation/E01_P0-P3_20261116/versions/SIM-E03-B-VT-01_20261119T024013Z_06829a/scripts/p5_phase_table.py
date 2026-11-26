#!/usr/bin/env python3
"""Reconstruct the representative P5 phase table from observations and offline labels."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def phase_coverage(study):
    labels = {
        row["step"]: row["stage"]
        for row in rows(study / "datasets/supervision/per_source/E02B__view_contact_01/physics_labels.jsonl")
    }
    paired = study / "datasets/observations/E02B__view_contact_01__nominal/paired_decisions.jsonl"
    coverage = {f"S{i}": Counter() for i in range(5)}
    for observation in rows(paired):
        vision = observation["vision"]["current_candidate_valid"]
        touch = observation["tactile"]
        touch_nonzero = touch["both_valid"] and max(touch["left"], touch["right"]) > 0
        stage = labels[observation["decision_step"]]
        counter = coverage[stage]
        counter["decisions"] += 1
        counter["current_vision"] += vision
        counter["valid_nonzero_tactile"] += touch_nonzero
        counter["simultaneous"] += vision and touch_nonzero
    return coverage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path, help="existing SIM-E03-B-VT-01 release")
    parser.add_argument("output", type=Path, help="new CSV pathname")
    args = parser.parse_args()
    fields = ("decisions", "current_vision", "valid_nonzero_tactile", "simultaneous")
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stage", *fields))
        for stage, counter in phase_coverage(args.study).items():
            writer.writerow((stage, *(counter[field] for field in fields)))


if __name__ == "__main__":
    main()
