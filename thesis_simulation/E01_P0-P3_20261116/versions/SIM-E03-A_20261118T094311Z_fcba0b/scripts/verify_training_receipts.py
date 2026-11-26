"""Independently reconcile train-only normalization and held-out replay receipts."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from study import check_root
from train_replay import (ALL, CONFIG, LEARNED, SPLIT, Inputs, require, read,
                          sha, step_features, write)


def compare_stat(data, observed):
    total = np.vstack(data).astype(np.float64)
    expected = np.std(total, axis=0, ddof=0)
    expected[expected < 1e-8] = 1.
    require(observed["rows"] == len(total) and
            bool(np.array_equal(np.mean(total,axis=0), observed["mean"])) and
            bool(np.array_equal(expected,observed["scale"])),
            "Saved normalization is not reproducible from its training feature arrays")


def verify(root):
    check_root(root)
    split, cfg = read(root/SPLIT), read(root/CONFIG)
    models = read(root/"results/training_manifest.json")
    pred = read(root/"results/prediction_manifest.json")
    expected = {(fold["fold_id"],trial,cond) for fold in split["folds"] for trial in fold["test"]
                for cond in cfg["test_conditions"]}
    actual = {(f["fold_id"],f["trial_id"],f["condition"]) for f in pred["predictions"]}
    require(actual == expected and len(actual)==len(pred["predictions"]),"Held-out prediction index mismatch")
    audits = []
    d = Inputs(root)
    for fold,built in zip(split["folds"],models["folds"]):
        name = fold["fold_id"]
        require(name == built["fold_id"],"Training receipt fold order mismatch")
        fold_dir = root/"models"/name
        normal = read(fold_dir/"normalization.json")
        logs = [json.loads(x) for x in (root/"logs/training_cwd"/(name+"_epochs.jsonl")).read_text().splitlines()]
        x = [d.tactile(t,"nominal") for t in fold["train"]]
        r = [d.robot(t) for t in fold["train"]]
        checked = {}
        for model in LEARNED:
            prior = normal[model]
            require(prior["training_trials"] == fold["train"] and prior["included_conditions"] == ["nominal"] and
                    prior["validation_or_test_rows_used"] == 0,
                    "Non-training sequence referenced by normalization")
            source = [step_features(model,tx,rx,cfg) for tx,rx in zip(x,r)]
            compare_stat(source,prior)
            receipt = built["methods"][model]
            seq = [s for s in logs if s["method"] == model]
            best = max(seq,key=lambda row:row["nominal_validation_macro_f1"])
            require(receipt["selected_epoch"]==best["epoch"] and
                    receipt["validation_macro_f1"]==best["nominal_validation_macro_f1"] and
                    receipt["executed_epochs"]==len(seq)<=cfg["training"]["max_epochs"] and
                    receipt["test_rows_used"]==0,"Selected checkpoint disagrees with validation-only trace")
            checked[model]=dict(norm_exact_recomputation=True,training_rows=prior["rows"],
                                validation_best_epoch=best["epoch"],executed_epochs=len(seq))
        rules = built["rule_params"]
        for method in ALL[:2]:
            options = [r for r in logs if r["method"]==method]
            best = max(options,key=lambda r:r["validation_macro_f1"])
            require(rules[method]["threshold_left_right_relative"]==[best["threshold_relative"]]*2 and
                    rules[method]["release_to_entry_ratio"]==best["release_to_entry_ratio"],
                    "Rule parameters disagree with validation-only grid trace")
        audits.append(dict(fold_id=name,learned_verification=checked,R0_validation_grid_checked=True))
    rejection = {m:Counter() for m in ALL}
    for entry in pred["predictions"]:
        p = root/entry["path"]
        require(sha(p)==entry["sha256"],"Prediction receipt hash differs")
        count=0
        with p.open(encoding="utf-8") as stream:
            for line in stream:
                count+=1
                for m,row in json.loads(line)["methods"].items():
                    if not row["decision_valid"]:
                        require(row["contact_state"] is None and row["contact_state_id"] is None and row["reject_reason"],
                                "Rejected output presents a contact label")
                        rejection[m][row["reject_reason"]]+=1
                        if row["raw_state"] is not None:
                            rejection[m]["raw_candidate_audit_only"]+=1
                    require(not row["score_calibrated"] and not row["slip"]["valid"] and not row["stability"]["valid"],
                            "Invalid real calibration/slip/stability scope")
        require(count==entry["rows"],"Predicted decision count differs")
    write(root/"audit/training_receipt_validation.json",dict(
        status="PASS",folds=audits,replayed_test_sequences=len(actual),replayed_decisions=pred["decisions"],
        all_prediction_hashes_rechecked=True,outputs_only_for_heldout_roles=True,
        reject_records={m:dict(c) for m,c in rejection.items()},
        frozen_training_manifest_sha256=sha(root/"results/training_manifest.json")))
    print("Independent train-only normalizer, model selection/grid and held-out prediction receipt checks PASS.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    verify(p.parse_args().root.resolve(strict=True))
