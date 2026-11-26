"""Evaluate authorized offline electronic-skin captures with explicit units and provenance."""
import argparse
from bisect import bisect_right, bisect_left
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import statistics

from record_calibration import CH, FIELDS, NAMES, PHASES, plan_read
from skin_study import require, save, sha


@dataclass(frozen=True)
class Protocol:
    reference_max_age_ns: int = 50_000_000
    loaded_settle_ns: int = 500_000_000
    minimum_stable_frames: int = 5
    minimum_independent_repeats: int = 5
    trigger_frames: int = 3
    trigger_minimum_N: float = 0.01
    trigger_minimum_adc_count: float = 1.0
    trigger_baseline_std_factor: float = 3.0
    hysteresis_force_match_tolerance_N: float = 0.01
    vendor_whole_force_min_N: float = 0.5
    vendor_whole_force_max_N: float = 20.0
    vendor_whole_relative_limit: float = 0.15


def stats(x):
    v = list(x)
    if not v:
        return None
    return dict(n=len(v), mean=statistics.fmean(v), median=statistics.median(v),
                std_population=statistics.pstdev(v), min=min(v), max=max(v))


def read_capture(root, plan):
    mf = root/"capture_manifest.json"
    meta = json.loads(mf.read_text(encoding="utf-8"))
    require(meta["scope"] in ("synthetic_test","authorized_export") and
            meta["hardware_opened_by_recorder"] is False and meta["host_monotonic_clock_per_trial"] is True,
            "Unknown acquisition provenance")
    require(meta["source_plan_sha256"]==sha(plan),"Capture and analysis trial plans differ")
    plan_rows=plan_read(plan)
    out=defaultdict(dict)
    verified={}
    for key,name in NAMES.items():
        csv_path=root/name
        digest=sha(csv_path)
        require(digest==meta["files"][name],f"Capture CSV checksum mismatch: {name}")
        verified[name]=digest
        with csv_path.open(newline="",encoding="utf-8") as f:
            reader=csv.DictReader(f)
            require(tuple(reader.fieldnames)==FIELDS[key], "Unexpected columns in "+name)
            n=0
            for row in reader:
                t=row["trial_id"]
                require(t in plan_rows and bool(row["clock_id"].strip()),"Unknown trial or missing clock")
                cells=out[t].setdefault(key,[])
                integer=int(row["time_ns"])
                require(integer>=0 and (not cells or integer>cells[-1]["time_ns"]),"Nonmonotonic packet time in "+name)
                row["time_ns"]=integer
                if key in ("ui_frame","sdk_frame"):
                    row["channels"]=tuple(float(row.pop(ch)) for ch in CH)
                    require(all(math.isfinite(z) for z in row["channels"]),"Nonfinite channel data")
                    row["sequence"]=int(row["sequence"])
                    require(not cells or row["sequence"]>cells[-1]["sequence"],"Nonmonotonic frame sequence")
                    if key=="ui_frame":
                        row["display_total_N"]=float(row["display_total_N"]) if row["display_total_N"] else None
                        require(row["display_total_N"] is None or math.isfinite(row["display_total_N"]),"Invalid display total")
                elif key=="reference":
                    row["force_N"]=float(row["force_N"])
                    require(bool(row["instrument_id"].strip()) and math.isfinite(row["force_N"]),"Invalid external reference")
                else:
                    require(row["phase"] in PHASES,"Unexpected physical protocol phase")
                cells.append(row)
                n+=1
            require(n==meta["counts"][key],"Recorded count mismatch in "+name)
    return out,plan_rows,meta,verified


def convert(channels, unit):
    if unit=="adc_count":
        return "adc_count",channels
    if unit=="N":
        return "N",channels
    require(unit=="mN","Missing declared device/UI channel unit")
    return "N",tuple(x/1000.0 for x in channels)


def nearest_preceding(table, times, t):
    i=bisect_right(times,t)-1
    return table[i] if i>=0 else None


def index_token(rows,kind):
    tokens={r["frame_token"]:r for r in rows if r["frame_token"]}
    require(len(tokens)==sum(bool(r["frame_token"]) for r in rows), "Repeated frame_token in "+kind)
    return tokens


def pairs(trial, sdk, ui):
    left,right=index_token(sdk,"SDK"),index_token(ui,"UI")
    output=defaultdict(lambda:[[] for _ in CH])
    shared=sorted(set(left) & set(right))
    clocks=[]
    incompatible=0
    totals=defaultdict(list)
    for key in shared:
        a,b=left[key],right[key]
        require(a["clock_id"]==b["clock_id"],"Frame token clock mismatch")
        sa,xa=convert(a["channels"],a["unit"])
        sb,xb=convert(b["channels"],b["unit"])
        clocks.append((b["time_ns"]-a["time_ns"])/1e6)
        if sa!=sb:
            incompatible+=1
            continue
        for i,(x,y) in enumerate(zip(xa,xb)):
            output[sa][i].append(x-y)
        if sa=="N" and b["display_total_N"] is not None:
            totals["sdk_sum_minus_ui_total_N"].append(math.fsum(xa)-b["display_total_N"])
            totals["ui_channel_sum_minus_ui_total_N"].append(math.fsum(xb)-b["display_total_N"])
    channels=[]
    for unit,per_channel in sorted(output.items()):
        for ch,vals in zip(CH,per_channel):
            v=stats(vals)
            channels.append(dict(trial_id=trial,channel_export_order=ch,unit=unit,paired_values=v["n"],
                                 mean_sdk_minus_ui=v["mean"],mean_abs_difference=statistics.fmean(map(abs,vals)),
                                 max_abs_difference=max(map(abs,vals)),exact_equal=sum(x==0 for x in vals)))
    return dict(exact_shared_tokens=len(shared),SDK_tokens_without_matching_UI=len(left)-len(shared),
                UI_tokens_without_matching_SDK=len(right)-len(shared),SDK_untokened_frames=len(sdk)-len(left),
                UI_untokened_frames=len(ui)-len(right),same_token_incompatible_unit=incompatible,
                indexed_export_order_only=True,SDK_UI_time_offset_ms=stats(clocks),
                aggregate_total_comparison_N={k:stats(v) for k,v in totals.items()}),channels


def associate(rows, phase_rows, ref_rows, cfg):
    starts=[r["time_ns"] for r in phase_rows]
    times=[r["time_ns"] for r in ref_rows]
    results=[]
    reference_stats=Counter()
    for r in rows:
        t=r["time_ns"]
        phase=nearest_preceding(phase_rows,starts,t)
        ref=nearest_preceding(ref_rows,times,t)
        age=t-ref["time_ns"] if ref else None
        require(age is None or age>=0,"Future reference in as-of association")
        valid=ref is not None and age<=cfg.reference_max_age_ns
        unit,values=convert(r["channels"],r["unit"])
        values_sum=math.fsum(values)
        payload=dict(time_ns=t,unit=unit,value=values_sum,
                     phase=phase["phase"] if phase else None,phase_age_ns=t-phase["time_ns"] if phase else None,
                     reference_N=ref["force_N"] if valid else None,
                     reference_age_ns=age,instrument=ref["instrument_id"] if valid else None,
                     reference_time_ns=ref["time_ns"] if valid else None,
                     ref_scope=("valid" if valid else "stale" if ref else "missing"))
        results.append(dict(payload,metric="60_channel_sum"))
        reference_stats[payload["ref_scope"]]+=1
        if r.get("display_total_N") is not None:
            results.append(dict(payload,unit="N",value=r["display_total_N"],metric="ui_display_total"))
    return results,dict(reference_stats)


def baseline(records):
    left=[r["value"] for r in records if r["phase"]=="baseline_pre"]
    right=[r["value"] for r in records if r["phase"]=="baseline_post"]
    return dict(pre=stats(left),post=stats(right),exact_zero_pre=sum(x==0 for x in left),
                exact_zero_post=sum(x==0 for x in right),
                pre_post_mean_change=statistics.fmean(right)-statistics.fmean(left) if left and right else None)


def trigger(records, pre, cfg):
    if pre is None or pre["n"]<cfg.minimum_stable_frames:
        return dict(status="insufficient_baseline_samples")
    active=[r for r in records if r["phase"] in ("loading","loaded")]
    if not active:
        return dict(status="loading_phase_unavailable")
    limit=max(cfg.trigger_minimum_N if records[0]["unit"]=="N" else cfg.trigger_minimum_adc_count,
              cfg.trigger_baseline_std_factor*pre["std_population"])
    if not any(r["reference_N"] is not None for r in active):
        return dict(status="no_independent_fresh_reference_during_load",threshold_above_baseline=limit)
    run=[]
    for r in active:
        positive=r["reference_N"] is not None and r["value"]>=pre["mean"]+limit
        if positive:
            run.append(r)
            if len(run)>=cfg.trigger_frames:
                onset=run[-cfg.trigger_frames]
                return dict(status="crossing_observed",threshold_above_baseline=limit,
                            trigger_onset_time_ns=onset["time_ns"],confirmed_time_ns=r["time_ns"],
                            independent_reference_N_at_onset=onset["reference_N"],
                            reference_age_ns_at_onset=onset["reference_age_ns"])
        else:
            run.clear()
    return dict(status="no_sustained_crossing",threshold_above_baseline=limit)


def stable(records, plan_item, cfg):
    stable=[r for r in records if r["phase"]=="loaded" and r["phase_age_ns"]>=cfg.loaded_settle_ns]
    full=dict(n_frames=len(stable), observed_output=stats(r["value"] for r in stable),
              planned_target_not_reference_N=plan_item["target_force_N"], quantity_unit=records[0]["unit"])
    if not stable:
        return full
    valid=[r for r in stable if r["reference_N"] is not None]
    scope="whole" if plan_item["geometry"]=="whole" else "point"
    full.update(matched_reference_rows=len(valid),external_reference_N=stats(r["reference_N"] for r in valid),
                stable_reference_age_ms=stats(r["reference_age_ns"]/1e6 for r in valid),
                reference_instrument_count=len({r["instrument"] for r in valid}),
                vendor_declared_15_percent_applies_only_to="whole compression within 0.5–20 N")
    if records[0]["unit"]!="N":
        full["force_error_status"]="not_applicable_ADC_not_calibrated"
        return full
    if len(valid)<cfg.minimum_stable_frames or full["reference_instrument_count"]!=1:
        full["force_error_status"]="insufficient_fresh_single_instrument_reference"
        return full
    errors=[r["value"]-r["reference_N"] for r in valid]
    full.update(force_error_status="matched_reference_N_estimated",bias_N=stats(errors),
                mean_abs_error_N=statistics.fmean(map(abs,errors)),
                rmse_N=math.sqrt(statistics.fmean(e*e for e in errors)))
    eligible=[r for r in valid if cfg.vendor_whole_force_min_N<=r["reference_N"]<=cfg.vendor_whole_force_max_N]
    rel=[abs(r["value"]-r["reference_N"])/r["reference_N"] for r in eligible] if scope=="whole" else []
    in_range=len(rel)>=cfg.minimum_stable_frames and len(eligible)==len(valid) and len(valid)==len(stable)
    full["vendor_15_percent_comparison"]=dict(
        eligible_scope_N_and_whole_frames=len(rel), threshold_disposition=("trial_comparison_complete" if in_range else "no_trial_conformance_claim"),
        diagnostic_relative_abs_error=stats(rel), frames_within_limit=sum(v<=cfg.vendor_whole_relative_limit for v in rel),
        all_eligible_frames_within_limit=(all(v<=cfg.vendor_whole_relative_limit for v in rel) if in_range else None))
    return full


def hysteresis(records,cfg):
    ups=[r for r in records if r["phase"]=="loading" and r["reference_N"] is not None]
    downs=sorted((r for r in records if r["phase"]=="unloading" and r["reference_N"] is not None),
                 key=lambda r:r["reference_N"])
    # Pair independent ramp observations only once, without interpolating force or channel values.
    keys=[r["reference_N"] for r in downs]
    tol=cfg.hysteresis_force_match_tolerance_N
    used=set()
    comparisons=[]
    delta=[]
    for a in ups:
        i=bisect_left(keys,a["reference_N"]-tol)
        j=bisect_right(keys,a["reference_N"]+tol)
        options=[k for k in range(i,j) if k not in used and a["instrument"]==downs[k]["instrument"]]
        if not options:
            continue
        k=min(options,key=lambda idx:(abs(keys[idx]-a["reference_N"]),idx))
        used.add(k)
        comparisons.append(downs[k]["value"]-a["value"])
        delta.append(abs(keys[k]-a["reference_N"]))
    return dict(loading_valid_ref_frames=len(ups),unloading_valid_ref_frames=len(downs),paired=len(comparisons),
                unloading_minus_loading_output=stats(comparisons),reference_mismatch_N=stats(delta))


def stats_by_metric(rows,plan_item,cfg):
    subsets=defaultdict(list)
    for r in rows:
        subsets[f"{r['metric']}_{r['unit']}"].append(r)
    return {
        k:dict(baseline=b0,trigger_10g=trigger(v,b0["pre"],cfg) if plan_item["load_id"]=="10g" else
               dict(status="not_10g_condition"),loaded=stable(v,plan_item,cfg),hysteresis=hysteresis(v,cfg))
        for k,v in subsets.items()
        for b0 in [baseline(v)]
    }


def seq_gaps(rows):
    return sum(b["sequence"]-a["sequence"]-1 for a,b in zip(rows,rows[1:]))


def trial_summary(trial,block,plan,cfg):
    phase=block.get("phase",[])
    sdk=block.get("sdk_frame",[])
    ui=block.get("ui_frame",[])
    reference=block.get("reference",[])
    clocks={r["clock_id"] for stream in block.values() for r in stream}
    require(len(clocks)==1,"Multiple capture clock IDs without an explicit timestamp map in "+trial)
    if phase:
        order=[PHASES.index(r["phase"]) for r in phase]
        require(order==sorted(set(order)), "Repeated or reversed phase in "+trial)
    identities=sorted({(r["device_address"],r["mode"],r["unit"]) for r in sdk})
    if sdk:
        require(all((r["mode"],r["unit"]) in (("adc","adc_count"),("device_force","mN"),("device_force","N")) for r in sdk),
                "Invalid SDK output mode in "+trial)
    require(len(identities)<=1,"Changed SDK endpoint or declared unit within one trial")
    if ui:
        require(len({(r["display_device"],r["unit"]) for r in ui})==1, "Changed UI endpoint or declared unit within one trial")
    a,diag_a=associate(sdk,phase,reference,cfg)
    b,diag_b=associate(ui,phase,reference,cfg)
    pairing,channels=pairs(trial,sdk,ui)
    return dict(trial_id=trial,side=plan["side"],manufacturer_asserted_sample=plan["manufacturer_sample"],
                geometry=plan["geometry"],site=plan["site"],load_id=plan["load_id"],replicate=int(plan["replicate"]),
                fixture_metadata={k:plan.get(k) or None for k in ("position_x_mm","position_y_mm",
                                                               "probe_geometry","fixture_tare_id")},
                clock_id=next(iter(clocks)),phase_markers=[r["phase"] for r in phase],phase_begins_ns={r["phase"]:r["time_ns"] for r in phase},
                SDK_frames=len(sdk),UI_frames=len(ui),external_reference_frames=len(reference),
                external_reference_instruments=sorted({r["instrument_id"] for r in reference}),
                SDK_sequence_id_gap_count=seq_gaps(sdk),UI_sequence_id_gap_count=seq_gaps(ui),
                device_addresses=sorted({r["device_address"] for r in sdk if r["device_address"]}),
                SDK_mode_unit_address=identities,SDK_reference_freshness=diag_a,UI_reference_freshness=diag_b,
                exact_token_pairing=pairing,
                measured=dict(SDK=stats_by_metric(a,plan,cfg),UI=stats_by_metric(b,plan,cfg))),channels


def replicate_analysis(trials,cfg):
    grouping=defaultdict(list)
    for tr in trials:
        for stream,metrics in tr["measured"].items():
            for metric,record in metrics.items():
                key=(tr["side"],tr["geometry"],tr["site"],tr["load_id"],stream,metric)
                grouping[key].append((tr,record))
    out=[]
    for k,records in sorted(grouping.items()):
        stable=[(tr,r["loaded"]) for tr,r in records if r["loaded"]["n_frames"]>=cfg.minimum_stable_frames]
        reps={tr["replicate"] for tr,_ in stable}
        require(len(reps)==len(stable),"Repeated replicate ID within comparison condition")
        force=[r for _,r in stable if r.get("force_error_status")=="matched_reference_N_estimated"]
        comparisons=[r["vendor_15_percent_comparison"] for r in force
                     if r["vendor_15_percent_comparison"]["threshold_disposition"]=="trial_comparison_complete"]
        estimates=[r["observed_output"]["mean"] for _,r in stable]
        variance=stats(estimates)
        if variance and abs(variance["mean"])>1e-12:
            cv=variance["std_population"]/abs(variance["mean"])
        else:
            cv=None
        out.append(dict(zip(("side","geometry","site","load_id","stream","metric"),k),
                        captured_trials=len(records),stable_distinct_repeats=len(reps),loaded_mean_across_repeats=variance,
                        loaded_mean_cv=cv,reference_force_repeat_count=len(force),
                        vendor_scope_repeat_count=len(comparisons),
                        vendor_15_percent_group_assessment=("compared_all_pass" if all(r["all_eligible_frames_within_limit"] for r in comparisons)
                            else "compared_failure_seen") if len(comparisons)>=cfg.minimum_independent_repeats else "insufficient_matching_repeats_or_scope"))
    return out


def flat_csv(path,records,columns):
    with path.open("x",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=columns)
        writer.writeheader()
        writer.writerows(records)


def evaluate(capture, plan, out, cfg):
    blocks,planned,manifest,hashes=read_capture(capture,plan)
    require(blocks,"No observations to analyze")
    out.mkdir(parents=True)
    metrics=[]; channels=[]
    for trial,block in sorted(blocks.items()):
        line,pairs_=trial_summary(trial,block,planned[trial],cfg)
        metrics.append(line)
        channels.extend(pairs_)
    repeated=replicate_analysis(metrics,cfg)
    gauges=defaultdict(set)
    for trial in metrics:
        for addr in trial["device_addresses"]:
            gauges[addr].add(trial["side"])
    estimates=[dict(side=r["side"],trial_id=r["trial_id"],geometry=r["geometry"],site=r["site"],load_id=r["load_id"],
                    replicate=r["replicate"],SDK_frames=r["SDK_frames"],UI_frames=r["UI_frames"],
                    external_reference_frames=r["external_reference_frames"],
                    exact_shared_tokens=r["exact_token_pairing"]["exact_shared_tokens"],
                    sdk_fresh_reference_frames=r["SDK_reference_freshness"].get("valid",0),
                    sdk_stale_reference_frames=r["SDK_reference_freshness"].get("stale",0),
                    sdk_missing_reference_frames=r["SDK_reference_freshness"].get("missing",0))
               for r in metrics]
    flat_csv(out/"trial_inventory.csv",estimates,list(estimates[0]))
    flat_csv(out/"exact_token_channel_comparison.csv",channels,
             ["trial_id","channel_export_order","unit","paired_values","mean_sdk_minus_ui","mean_abs_difference",
              "max_abs_difference","exact_equal"])
    save(out/"calibration_metrics.json",dict(
        schema_version=1,status="ANALYZED_SYNTHETIC_FIXTURE_ONLY" if manifest["scope"]=="synthetic_test" else "ANALYZED_AUTHORIZED_EXPORT",
        source_scope=manifest["scope"],hardware_validated_by_analysis=False,hardware_io=False,
        protocol=vars(cfg),source_capture_manifest_sha256=sha(capture/"capture_manifest.json"),source_trial_plan_sha256=sha(plan),
        exact_source_csv_sha256=hashes,planned_trials=len(planned),input_trials=len(blocks),
        uncaptured_trials=sorted(set(planned)-set(blocks)),trials=metrics,replicate_summaries=repeated,
        device_address_asserted_sides={k: sorted(v) for k,v in gauges.items()},
        device_address_cross_side_conflicts=sorted(k for k,v in gauges.items() if len(v)>1),
        reference_rule="only common-clock latest timestamp <= acquisition and age <= 50 ms; target mass not substituted",
        channel_equivalence_rule="exact opaque shared frame token only, declared compatible units, exported order, no inferred layout",
        ADC_scope="native ADC counts retained, never converted into force",
        manufacturer_scope="±15% evaluation limited to actual independently matched whole-compression [0.5,20] N",
        evidence_claim="offline calculation only; finite observed samples do not certify hardware channel order, calibration, or force claims"))
    print(f"Analyzed {len(metrics)} trials in {manifest['scope']} scope.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture",type=Path,required=True)
    parser.add_argument("--plan",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    opts=parser.parse_args()
    evaluate(opts.capture.resolve(strict=True),opts.plan.resolve(strict=True),opts.out.resolve(),Protocol())
