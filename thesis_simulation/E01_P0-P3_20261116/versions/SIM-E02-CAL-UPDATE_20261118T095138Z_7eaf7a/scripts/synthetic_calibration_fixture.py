"""Emit fake electronic-skin bench records for pipeline validation only."""
import argparse
import json
from pathlib import Path
import sys

from record_calibration import plan_read
from skin_study import require

M = 1_000_000
CLOCK = "synthetic_common_monotonic_clock"
PHASES = ((0,"baseline_pre"),(100,"loading"),(160,"loaded"),(900,"unloading"),(980,"baseline_post"))
SAMPLES = list(range(0,181,20)) + list(range(660,881,20)) + list(range(900,1081,20))


def emit(plan,stream):
    selected=[f"left_whole_centered_platen_1N_r{i}" for i in range(1,6)]
    selected+=["right_whole_centered_platen_10g_r1","left_point_edge_mark_10g_r1"]
    require(all(t in plan for t in selected),"Synthetic protocol IDs not in requested plan")
    for trial in selected:
        p=plan[trial]
        desired=float(p["target_force_N"])
        adc=p["side"]=="right"
        address=10 if not adc else 11
        events=[]
        def add(stamp,kind,**data):
            events.append(dict(kind=kind, trial_id=trial, time_ns=stamp*M, clock_id=CLOCK, **data))
        for t,s in PHASES:
            add(t,"phase",phase=s)
        for i,t in enumerate(SAMPLES):
            if t<100 or t>=980:
                scale=0.
            elif t in (100,120,140):
                scale={100:.25,120:.5,140:.75}[t]
            elif t>=900:
                scale={900:.75,920:.5,940:.25,960:0}[t]
            else:
                scale=1.
            ref=desired*scale
            # No preceding reference at the first frame; future reference must not be used.
            # Leave one other intentionally stale as-of measurement in the ADC branch.
            if t>0 and not(adc and t in (660,680,700)):
                add(t-2,"reference",force_N=ref,instrument_id="synthetic_external_gauge")
            force=ref*1.02
            total=120*scale
            sdk=([total/60]*60) if adc else ([force*1000/60]*60)
            ui=([total/60]*60) if adc else ([force/60]*60)
            token="synthetic-token-"+str(i)
            add(t,"sdk_frame",sequence=i,frame_token=token,device_address=address,
                mode="adc" if adc else "device_force",unit="adc_count" if adc else "mN",values=sdk)
            add(t+1,"ui_frame",sequence=i,frame_token=("synthetic-unmatched-token" if i==0 else token),
                display_device="synthetic_"+p["side"], unit="adc_count" if adc else "N",
                display_total_N=None if adc else force,values=ui)
        for e in sorted(events,key=lambda x:x["time_ns"]):
            stream.write(json.dumps(e,allow_nan=False,separators=(",",":"))+"\n")


def audit(path):
    data=json.loads(path.read_text(encoding="utf-8"))
    require(data["status"]=="ANALYZED_SYNTHETIC_FIXTURE_ONLY" and data["hardware_validated_by_analysis"] is False,
            "Synthetic fixture appears to validate real hardware")
    tr={r["trial_id"]:r for r in data["trials"]}
    r=tr["right_whole_centered_platen_10g_r1"]
    require(r["SDK_reference_freshness"].get("missing")==1 and r["SDK_reference_freshness"].get("stale",0)>=1,
            "Reference missing/stale canary failed")
    require(r["exact_token_pairing"]["SDK_tokens_without_matching_UI"]==1 and
            r["exact_token_pairing"]["UI_tokens_without_matching_SDK"]==1,
            "Forbidden nearest-timestamp substitution for missing frame token")
    adc=r["measured"]["SDK"]["60_channel_sum_adc_count"]
    require(adc["loaded"]["force_error_status"]=="not_applicable_ADC_not_calibrated"
            and adc["trigger_10g"]["status"]=="crossing_observed","ADC scope or trigger fixture failed")
    p=tr["left_point_edge_mark_10g_r1"]["measured"]["SDK"]["60_channel_sum_N"]
    require(p["loaded"]["vendor_15_percent_comparison"]["all_eligible_frames_within_limit"] is None and
            p["trigger_10g"]["status"]=="crossing_observed","Low-load/point trial left its permitted scope")
    repeat=[g for g in data["replicate_summaries"] if g["side"]=="left" and g["geometry"]=="whole" and
            g["load_id"]=="1N" and g["stream"]=="SDK"]
    require(len(repeat)==1 and repeat[0]["stable_distinct_repeats"]==5 and
            repeat[0]["vendor_15_percent_group_assessment"]=="compared_all_pass","Synthetic repeats not reconciled")
    require(tr["left_whole_centered_platen_1N_r1"]["measured"]["SDK"]["60_channel_sum_N"]["hysteresis"]["paired"]>=3,
            "Loading/unloading shared reference fixture lost")
    print("PASS synthetic only: stdin, frame-token mismatch, stale/missing, ADC units, 5 repeats, point scope and ramps.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    spec=p.add_mutually_exclusive_group(required=True)
    spec.add_argument("--plan",type=Path)
    spec.add_argument("--assert-metrics",type=Path)
    args=p.parse_args()
    if args.plan:
        emit(plan_read(args.plan),sys.stdout)
    else:
        audit(args.assert_metrics)
