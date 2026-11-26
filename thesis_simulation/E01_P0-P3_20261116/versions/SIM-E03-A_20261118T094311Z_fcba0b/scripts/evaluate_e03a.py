"""Score the frozen test groups and their causal contact events without selecting parameters."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np

NAMES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")
METHODS = ("R0_instant", "R0_quality", "M0_prototype", "M1_prototype", "robot_diagnostic")
CONDITIONS = ("nominal", "delay30", "drop_burst")
EVENTS = ("first_contact", "second_side_contact", "contact_loss", "contact_recovery")
SECONDARY = "contact_recovery_any_contact"
DATA = Path("datasets/derived")
TIMESTEP = 0.01
REJECT = -1


def check(test, message):
    if not test:
        raise ValueError(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_jsonl(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f]


def write_json(path, data):
    with path.open("x", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write("\n")


def write_csv(path, data, fields):
    with path.open("x", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(data)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for p in iter(lambda: stream.read(1024*1024), b""):
            h.update(p)
    return h.hexdigest()


def ratio(num, den):
    return float(num/den) if den else None


def confusion(y, z):
    matrix = np.zeros((4, 5), dtype=np.int64)
    mapped = np.where(z == REJECT, 4, z)
    check(np.all((0 <= y) & (y < 4)) and np.all((0 <= mapped) & (mapped < 5)), "Unknown class")
    np.add.at(matrix, (y, mapped), 1)
    return matrix


def score(matrix):
    supports = matrix.sum(axis=1)
    predictions = matrix[:,:4].sum(axis=0)
    true_pos = np.diag(matrix[:,:4])
    n = int(matrix.sum())
    accepted = int(matrix[:,:4].sum())
    correct = int(true_pos.sum())
    classes = []
    f1_seen = []
    for i, label in enumerate(NAMES):
        p = ratio(true_pos[i], predictions[i])
        r = ratio(true_pos[i], supports[i])
        f1 = ratio(2*true_pos[i], supports[i] + predictions[i]) if supports[i] else None
        if f1 is not None:
            f1_seen.append(f1)
        classes.append(dict(class_id=i, class_name=label, support=int(supports[i]),
                            predicted=int(predictions[i]), true_positive=int(true_pos[i]),
                            precision=p, recall=r, f1=f1, class_estimable=bool(supports[i])))
    return dict(confusion=matrix.tolist(), classes=classes,
                macro_f1=float(np.mean(f1_seen)) if f1_seen else None,
                macro_f1_supported_classes=len(f1_seen), decisions=n, accepted=accepted, correct=correct,
                rejected=n-accepted, reject_rate=ratio(n-accepted,n),
                reject_duration_s=round((n-accepted)*TIMESTEP,12),
                accuracy_all=ratio(correct,n), accuracy_accepted=ratio(correct,accepted),
                correct_and_valid_all=ratio(correct,n))


def np_read(path):
    with np.load(path, allow_pickle=False) as x:
        return {k:x[k] for k in x.files}


def statuses(field):
    check(field is None or type(field) is int and 0 <= field < len(NAMES),
          "Expected a nullable integer contact class")
    return REJECT if field is None else field


def output_arrays(seq, clock, valid_observation):
    check(len(seq) == len(clock), "Prediction decisions do not cover full test trial")
    coded = {}
    for method in METHODS:
        raw, accepted, reasons = [], [], []
        for i, row in enumerate(seq):
            check(math.isclose(row["decision_time_s"],clock[i],abs_tol=1e-10,rel_tol=0) and set(row["methods"])==set(METHODS),
                  "Prediction clock or method inventory mismatch")
            event = row["methods"][method]
            raw_code = statuses(event["raw_state"])
            gated = statuses(event["contact_state_id"])
            check(event["decision_valid"] is (gated != REJECT) and
                  event["contact_state"] == (NAMES[gated] if gated != REJECT else None),
                  "Invalid prediction interface validity")
            reason = event["reject_reason"]
            check((gated == REJECT and isinstance(reason,str) and reason) or (gated != REJECT and reason is None),
                  "Ambiguous reject reason")
            check(event["score_calibrated"] is False, "Prototype scores marked as calibrated")
            for label in ("slip","stability"):
                check(event[label] == {"value":None,"valid":False}, "Slip or stability cannot be assigned")
            if gated != REJECT and not valid_observation[i] and method != "robot_diagnostic":
                raise ValueError("Method without hold returned valid on missing tactile")
            raw.append(raw_code)
            accepted.append(gated)
            reasons.append(reason)
        coded[method] = (np.asarray(raw,dtype=np.int8), np.asarray(accepted,dtype=np.int8), reasons)
    return coded


def runs(mask):
    edge = np.diff(np.r_[False, mask, False].astype(np.int8))
    return zip(np.flatnonzero(edge==1).tolist(), np.flatnonzero(edge==-1).tolist())


def state_string(value):
    return NAMES[value] if value >= 0 else None


def classify_false(y, z):
    if y == 0:
        return "false_contact"
    if z == 0:
        return "false_release"
    return "wrong_contact_side"


def transitions_gated(y, gate, clock, steps, reasons, key, policy_n):
    rejects = []
    trigger = []
    for reason in sorted(set(r for r in reasons if r)):
        missing = np.asarray([r==reason for r in reasons])
        for i,j in runs(missing):
            rejects.append(dict(**key, reject_reason=reason, start_time_s=float(clock[i]),
                                end_time_s=float(clock[j-1]), start_step=int(steps[i]), end_step=int(steps[j-1]),
                                decisions=j-i, duration_s=round((j-i)*TIMESTEP,12)))
    for physical in range(len(NAMES)):
        for predicted in range(len(NAMES)):
            if predicted == physical:
                continue
            for i,j in runs((y==physical) & (gate==predicted)):
                if j-i >= policy_n:
                    trigger.append(dict(**key, trigger_type=classify_false(physical,predicted),
                                        truth=state_string(physical), output=state_string(predicted),
                                        onset_time_s=float(clock[i]), confirmed_time_s=float(clock[i+policy_n-1]),
                                        end_time_s=float(clock[j-1]), onset_step=int(steps[i]),
                                        end_step=int(steps[j-1]), decisions=j-i))
    return rejects, sorted(trigger,key=lambda e:e["onset_step"])


def code(val):
    if type(val) is int:
        check(0 <= val < len(NAMES), "Unknown event state index")
        return val
    check(val in NAMES, "Unknown physical event state "+str(val))
    return NAMES.index(val)


def finite_or_null(value):
    return float(value) if value is not None and np.isfinite(value) else None


def confirm(eligible, prediction, target, n, phase_start):
    """Match the leading qualified run, rejecting pre-evidence activation."""
    blocked = False
    accepted = 0
    onset = None
    pre_active = False
    premature_count = 0
    possible = np.flatnonzero(eligible)
    if not len(possible):
        return None, None, False, 0
    last = int(possible[-1])
    if phase_start and prediction[phase_start-1] == target:
        blocked = True
        pre_active = True
        premature_count = 1
    for i in range(phase_start,last+1):
        o = int(prediction[i])
        if o != target:
            if o != REJECT:
                blocked = False
            accepted = 0
            onset = None
            continue
        if not eligible[i]:
            if not blocked:
                premature_count += 1
            blocked = True
            accepted = 0
            onset = None
            continue
        if not blocked:
            if not accepted:
                onset = i
            accepted+=1
            if accepted == n:
                return onset, i, pre_active, premature_count
    return None, None, pre_active, premature_count


def event_specs(meta):
    """Yield exact-state events and the independently declared binary recovery endpoint."""
    transitions = meta["transitions"]
    for event in meta["events"]:
        yield event
        if event["event"] != "contact_recovery":
            continue
        next_release = next((node for node in transitions
                             if node["physics_step"] > event["physics_step"] and node["to_state"] == 0),None)
        stop = next_release["physics_step"] if next_release else transitions[-1]["target_stop_step"]
        stop_time = next_release["time_s"] if next_release else transitions[-1]["target_stop_time_s"]
        yield dict(event,event=SECONDARY,target_stop_step=stop,target_stop_time_s=stop_time)


def event_rows(meta, audit, y, feature, gate, key, cfg):
    step = audit["decision_step"]
    clock = audit["decision_time_s"]
    source = audit["source_step"]
    delivery = audit["delivery_time_s"]
    valid = (feature[:,2] > 0) & (feature[:,3] > 0)
    robot_clock = audit["robot_source_time_s"]
    horizon_s = cfg["fixed_event_horizon_s"]
    n = cfg["consecutive_valid_decisions_required"]
    dt = meta["physical_step_s"]
    horizon_steps = round(horizon_s/dt)
    result = []
    short = []
    for event in event_specs(meta):
        name = event["event"]
        is_secondary = name==SECONDARY
        check(name in (*EVENTS,SECONDARY),"Unregistered event " + name)
        start, stop = event["physics_step"], event["target_stop_step"]
        first_time = event["time_s"]
        target = 1 if is_secondary else code(event["to_state"])
        check_y = (y>0).astype(np.int8) if is_secondary else y
        check_gate = np.where(gate==REJECT,REJECT,(gate>0).astype(np.int8)) if is_secondary else gate
        check(start < stop,"Target phase must have positive duration")
        physical = (step>=start) & (step<stop)
        use = physical & (step<=start+horizon_steps)
        check(np.all(check_y[physical] == target),"Dense event labels disagree with physical target phase")
        fresh = (source>=start) & (source<stop) & (audit["delivery_step"]>=source) & (audit["delivery_step"]<=step)
        tactile = use & valid & fresh
        poses = np.flatnonzero(tactile)
        modality = "public_robot_feedback" if key["method"]=="robot_diagnostic" else "causal_abstract_tactile"
        if modality == "public_robot_feedback":
            target_signal = use & (robot_clock >= first_time-1e-10) & (robot_clock < event["target_stop_time_s"]-1e-10) & (robot_clock <= clock+1e-10)
            relevant_time = float(np.min(robot_clock[target_signal])) if target_signal.any() else None
        else:
            target_signal = tactile
            relevant_time = float(np.min(delivery[poses])) if len(poses) else None
        positions = np.flatnonzero(target_signal)
        proof = float(np.min(delivery[poses])) if len(poses) else None
        first_packet = int(poses[0]) if len(poses) else None
        observable = any(j-i>=n for i,j in runs(target_signal))
        tactile_confirmable = any(j-i>=n for i,j in runs(tactile))
        phase_start = int(np.searchsorted(step,start,side="left"))
        before = phase_start > 0 and check_gate[phase_start-1] == target
        early_outputs = (check_gate==target) & use & (clock < relevant_time - 1e-10) if relevant_time is not None else (check_gate==target)&use
        onset,decision,active_at_evidence,premature = confirm(target_signal,check_gate,target,n,phase_start)
        if decision is not None:
            outcome = "matched"
        elif not physical.any():
            outcome = "no_100hz_acquisition_in_physical_state"
        elif not use.any():
            outcome = "outside_frozen_horizon"
        elif not len(positions):
            outcome = "no_legal_modality_observation_in_phase"
        elif not observable:
            outcome = "insufficient_legal_ticks_for_confirmation"
        elif before or active_at_evidence or premature:
            outcome = "no_post_evidence_target_onset"
        else:
            outcome = "missed_confirmable_event"
        confirmation = float(clock[decision]) if decision is not None else None
        first_pred = float(clock[onset]) if onset is not None else None
        if confirmation is not None:
            check(relevant_time is not None and confirmation >= relevant_time-1e-10 and confirmation >= first_time-1e-10,
                  "Accepted event precedes physical event or first legal observation")
        accepted_target = np.flatnonzero(use & (check_gate==target))
        early_target = np.flatnonzero(early_outputs)
        row = dict(**key, event=name, truth_from_state=state_string(code(event["from_state"])),
                   truth_target_state="any_contact" if is_secondary else state_string(target),
                   endpoint="secondary_binary" if is_secondary else "primary_exact_class",
                   physical_event_step=start, physical_event_time_s=first_time,
                   target_stop_step=stop, target_stop_time_s=event["target_stop_time_s"],
                   physical_state_duration_s=round((stop-start)*dt,12), n_100hz_acquisitions_in_phase=int(physical.sum()),
                   n_100hz_ticks_in_frozen_horizon=int(use.sum()),
                   legal_tactile_ticks=int(tactile.sum()), legal_tactile_sources=len(set(source[tactile])),
                   first_legal_tactile_source_time_s=finite_or_null(audit["source_time_s"][first_packet]) if first_packet is not None else None,
                   first_legal_tactile_delivery_time_s=proof,
                   first_legal_tactile_decision_time_s=float(clock[first_packet]) if first_packet is not None else None,
                   legal_tactile_confirmation_opportunity=tactile_confirmable, input_modality=modality,
                   first_relevant_input_time_s=relevant_time, modality_legal_ticks=int(target_signal.sum()),
                   modality_confirmation_opportunity=observable, previous_prediction_target=bool(before),
                   pre_evidence_target_ticks=int(early_outputs.sum()), pre_evidence_target_active_at_legal_beginning=active_at_evidence,
                   premature_target_onsets=premature,
                   first_accepted_target_in_phase_time_s=float(clock[accepted_target[0]]) if len(accepted_target) else None,
                   first_pre_evidence_accepted_target_time_s=float(clock[early_target[0]]) if len(early_target) else None,
                   predicted_onset_time_s=first_pred, predicted_confirmation_time_s=confirmation,
                   physical_to_onset_s=round(first_pred-first_time,12) if first_pred is not None else None,
                   physical_to_confirmation_s=round(confirmation-first_time,12) if confirmation is not None else None,
                   first_legal_input_to_confirmation_s=round(confirmation-relevant_time,12) if confirmation is not None else None,
                   first_legal_input_to_onset_s=round(first_pred-relevant_time,12) if first_pred is not None else None,
                   matched=decision is not None, evaluation_outcome=outcome)
        result.append(row)
        if (stop-start)*dt < n*TIMESTEP:
            short.append(row)
    return result, short


def group_keys(trial):
    return dict(fold_id=trial["fold_id"], condition=trial["condition"], method=trial["method"])


def rollup(data, axes):
    groups=defaultdict(list)
    for rec in data:
        groups[tuple(rec[k] for k in axes)].append(rec)
    return groups


def aggregate_classification(entries, per):
    axes=("fold_id","condition","method") if per=="fold" else ("condition","method")
    result=[]
    for key,recs in sorted(rollup(entries,axes).items()):
        record=dict(zip(axes,key))
        if per=="pooled":
            t=[r["trial_id"] for r in recs]
            check(len(t)==len(set(t)),"A physical source appears more than once in pooled test combination")
        record.update(trials=len({r["trial_id"] for r in recs}),
                      source_groups=len({r["source_group_id"] for r in recs}),
                      gated=score(sum(np.asarray(r["gated"]["confusion"]) for r in recs)),
                      raw=score(sum(np.asarray(r["raw"]["confusion"]) for r in recs)))
        result.append(record)
    return result


def med(values):
    return float(np.median(values)) if values else None


def summarize_events(entries):
    axes=("condition","method","event")
    result=[]
    for name,fields in (("pooled",axes),("fold",("fold_id",)+axes),("trial",("fold_id","trial_id","source_group_id")+axes)):
        for key,recs in sorted(rollup(entries,fields).items()):
            matched=[r for r in recs if r["matched"]]
            reasons=Counter(r["evaluation_outcome"] for r in recs)
            assessable=sum(r["modality_confirmation_opportunity"] for r in recs)
            result.append(dict(level=name,**dict(zip(fields,key)),physically_present_events=len(recs),
                               assessable_events=assessable, matched=len(matched),
                               match_fraction_all=ratio(len(matched),len(recs)),
                               match_fraction_assessable=ratio(len(matched),assessable),
                               no_tick=reasons["no_100hz_acquisition_in_physical_state"],
                               no_legal_input=reasons["no_legal_modality_observation_in_phase"],
                               insufficient_ticks=reasons["insufficient_legal_ticks_for_confirmation"],
                               pre_active_or_premature=reasons["no_post_evidence_target_onset"],
                               confirmable_misses=reasons["missed_confirmable_event"],
                               outside_horizon=reasons["outside_frozen_horizon"],
                               physical_to_confirmation_median_s=med([m["physical_to_confirmation_s"] for m in matched]),
                               input_to_confirmation_median_s=med([m["first_legal_input_to_confirmation_s"] for m in matched]),
                               physical_to_onset_median_s=med([m["physical_to_onset_s"] for m in matched])))
    return result


def collect(root, config, split, predictions_path):
    per_trial, event_data, short, reject_data, trigger_data, failures = [],[],[],[],[],[]
    observed_test = set()
    sources = {}

    def remember(path):
        rel=str(path.relative_to(root) if root in path.parents else path)
        if rel not in sources:
            sources[rel]=digest(path)
        return path

    for conf in ("configs/event_evaluation.json","configs/split_manifest.json","results/prediction_manifest.json"):
        remember(root/conf)
    for fold in split["folds"]:
        fold_id=fold["fold_id"]
        test=fold["test"]
        for trial in test:
            meta=read_json(remember(root/DATA/"audit"/(trial+"_events.json")))
            group=meta["source_group_id"]
            check(group not in observed_test,"Pooled held-out source group repeated")
            observed_test.add(group)
            y=np_read(remember(root/DATA/"labels"/(trial+".npz")))["y"]
            for condition in CONDITIONS:
                audit=np_read(remember(root/DATA/"audit"/condition/(trial+".npz")))
                feature=np_read(remember(root/DATA/"observations"/condition/(trial+".npz")))["X"]
                decisions=audit["decision_time_s"]
                steps=audit["decision_step"]
                check(len(feature)==len(y)==len(decisions)==len(steps) and np.all(np.diff(steps)>0),
                      "Incomplete physical test indexes")
                check(np.allclose(np.diff(decisions),TIMESTEP,atol=1e-9,rtol=0),
                      "Test decision clock differs from frozen 100 Hz")
                valid=(feature[:,2]>0) & (feature[:,3]>0)
                check(np.all(np.isfinite(audit["source_time_s"][valid])) and
                      np.all(np.isfinite(audit["delivery_time_s"][valid])) and
                      np.all(audit["source_step"][valid] <= audit["delivery_step"][valid]) and
                      np.all(audit["delivery_step"][valid] <= steps[valid]) and
                      np.all(np.isfinite(audit["robot_source_time_s"])) and
                      np.all(audit["robot_source_time_s"] <= decisions+1e-10),
                      "Evaluation encountered future or invalid accepted source")
                p=predictions_path/fold_id/condition/(trial+".jsonl")
                predictions=read_jsonl(remember(p))
                for method,(raw,gate,reasons) in output_arrays(predictions,decisions,valid).items():
                    key=dict(fold_id=fold_id, condition=condition, trial_id=trial, source_group_id=group, method=method)
                    per_trial.append(dict(**key, gated=score(confusion(y,gate)), raw=score(confusion(y,raw))))
                    e,s=event_rows(meta,audit,y,feature,gate,key,config)
                    event_data.extend(e)
                    short.extend(s)
                    rej,trig=transitions_gated(y,gate,decisions,steps,reasons,key,config["consecutive_valid_decisions_required"])
                    reject_data.extend(rej)
                    trigger_data.extend(trig)
                    for i in np.flatnonzero((gate!=y)|(raw!=y)):
                        failures.append(dict(**key, decision_step=int(steps[i]),decision_time_s=float(decisions[i]),
                                             truth=state_string(y[i]),raw_output=state_string(raw[i]),gated_output=state_string(gate[i]),
                                             kind="rejected" if gate[i]==REJECT else "wrong_state" if gate[i]!=y[i] else "raw_only_wrong",
                                             reason=reasons[i], tactile_valid=bool(valid[i]),
                                             tactile_expired=bool(feature[i,5]>0),
                                             actual_source_time_s=finite_or_null(audit["source_time_s"][i]),
                                             actual_delivery_time_s=finite_or_null(audit["delivery_time_s"][i])))
    return per_trial,event_data,short,reject_data,trigger_data,failures,sources


def main(root, prediction_path, out):
    cfg = read_json(root/"configs/event_evaluation.json")
    split = read_json(root/"configs/split_manifest.json")
    check(cfg["schema_version"]==1 and 0 < cfg["fixed_event_horizon_s"] <= 1 and
          cfg["consecutive_valid_decisions_required"]>=2 and tuple(cfg["event_names"])==EVENTS and
          cfg["secondary_event_names"]==[SECONDARY],
          "Invalid event evaluation freeze")
    trial,event,short,reject,trigger,fail,trace=collect(root,cfg,split,prediction_path)
    by_fold=aggregate_classification(trial,"fold")
    pooled=aggregate_classification(trial,"pooled")
    ee=summarize_events(event)
    packet=dict(schema_version=1, per_trial=trial, per_fold=by_fold, pooled=pooled, event_summary=ee,
                evidence_scope="Held-out 100 Hz abstract tactile offline prototype decisions",
                labels=list(NAMES), confusion_truth_rows=list(NAMES), confusion_output_columns=[*NAMES,"reject_or_unavailable"],
                reject_duration_convention="N rejected decision slots × 0.01 s; time slots can outlast last source stamp",
                precision_zero_denominator="null if no predictions; unsupported class F1/recall null, macro over supported classes",
                source_group_tests_are_disjoint=True, event_protocol=cfg, trace_sources=trace)
    out.mkdir(parents=True,exist_ok=True)
    metric = []
    classes = []
    for scope,entries in (("trial",trial),("fold",by_fold),("pooled",pooled)):
        for r in entries:
            dims={k:r.get(k) for k in ("fold_id","condition","trial_id","source_group_id","method")}
            for which in ("gated","raw"):
                score0=r[which]
                base=dict(level=scope,**dims,output_mode=which)
                flat=dict(base,**{k:v for k,v in score0.items() if k not in ("classes","confusion")})
                flat["confusion_json"]=json.dumps(score0["confusion"], separators=(",",":"))
                metric.append(flat)
                classes.extend(dict(base,**c) for c in score0["classes"])
    key=list(trial[0])[:5]
    write_csv(out/"evaluation_metrics.csv",metric,list(metric[0]))
    write_csv(out/"class_metrics.csv",classes,list(classes[0]))
    write_csv(out/"event_results.csv",event,list(event[0]))
    write_csv(out/"short_state_cases.csv",short,list(event[0]))
    write_csv(out/"event_summary.csv",ee,list(dict.fromkeys(k for r in ee for k in r)))
    write_csv(out/"reject_intervals.csv",reject,key+["reject_reason","start_time_s","end_time_s","start_step","end_step","decisions","duration_s"])
    write_csv(out/"false_trigger_episodes.csv",trigger,key+["trigger_type","truth","output","onset_time_s","confirmed_time_s","end_time_s",
                                                           "onset_step","end_step","decisions"])
    write_csv(out/"failure_cases.csv",fail,key+["decision_step","decision_time_s","truth","raw_output","gated_output","kind","reason",
                                               "tactile_valid","tactile_expired","actual_source_time_s","actual_delivery_time_s"])
    packet["artifact_sha256"] = {name:digest(out/name) for name in (
        "evaluation_metrics.csv","class_metrics.csv","event_results.csv","event_summary.csv","short_state_cases.csv",
        "reject_intervals.csv","false_trigger_episodes.csv","failure_cases.csv")}
    write_json(out/"evaluation_summary.json",packet)
    print(f"Scored {len(trial)} trial/condition/method combinations, {len(event)} event-matches, "
          f"{len(reject)} rejected intervals, {len(trigger)} false-trigger intervals.",flush=True)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--predictions",type=Path,help="Existing replay directory containing fold/condition/trial files")
    p.add_argument("--out",type=Path,help="Separate metrics destination, defaults to ROOT/results")
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    main(root,(a.predictions or root/"predictions").resolve(strict=True),(a.out or root/"results").resolve())
