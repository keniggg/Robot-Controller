"""Regression for the one-way native tactile observation boundary."""
import argparse
from pathlib import Path
import shutil
import tempfile

from reuse_native_tactile import OBSERVATION_FIELDS, shadow
from reuse_research_replay import line, lines, read, require, sha, write


def verify(versions, sensor, output):
    with tempfile.TemporaryDirectory() as test_path:
        root = Path(test_path)
        tests = [
            ("truth_field_with_rehashed_receipt", {"target_contact_state_gt": "bilateral"}, True,
             "Invalid nominal causal observation"),
            ("future_delivery_with_rehashed_receipt", {"delivery_time_s": 45.0}, True,
             "Invalid nominal causal observation"),
            ("input_digest_mismatch", {"virtual_tactile_left": 0.99}, False,
             "Isolated sensor partition no longer matches"),
        ]
        source_packets = list(lines(sensor / "abstract_tactile_observations.jsonl"))
        require(set(source_packets[0]) == OBSERVATION_FIELDS, "Unexpected sensor input schema")
        cases = []
        for name, changes, rehash, expected in tests:
            input_dir = root / name
            input_dir.mkdir()
            shutil.copyfile(sensor / "public_joint_feedback.jsonl", input_dir / "public_joint_feedback.jsonl")
            modified = input_dir / "abstract_tactile_observations.jsonl"
            with modified.open("x", encoding="utf-8") as stream:
                line(stream, {**source_packets[0], **changes})
                for candidate in source_packets[1:]:
                    line(stream, candidate)
            meta = read(sensor / "sensor_emission_result.json")
            if rehash:
                meta["abstract_tactile_sha256"] = sha(modified)
            meta["source"] = "/unavailable/for_the_consumer/native_raw.jsonl"
            write(input_dir / "sensor_emission_result.json", meta)
            try:
                shadow(versions, root / ("output_" + name), input_dir)
            except ValueError as err:
                require(expected in str(err), f"{name} rejected for an unexpected reason: {err}")
                cases.append({"case": name, "status": "PASS_rejected", "message": str(err)})
            else:
                raise AssertionError(f"safety contract accepted {name}")
    write(output, {"scope": "software_fixture", "tests_passed": len(cases), "tests": cases, "physical_trials": 0})
    print(len(cases), "native tactile boundary regressions rejected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--sensor-output", type=Path, required=True)
    parser.add_argument("--result", type=Path, required=True)
    args = parser.parse_args()
    verify(args.versions, args.sensor_output, args.result)
