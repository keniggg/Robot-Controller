"""Record an authorized file or stdin bench stream. This program never opens a hardware device."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

from skin_study import require, save, sha

CH=tuple(f"ch_{i:02d}" for i in range(1,61))
PHASES=("baseline_pre","loading","loaded","unloading","baseline_post")
BASE=("trial_id","time_ns","clock_id")
FIELDS={
    "sdk_frame":(*BASE,"sequence","frame_token","device_address","mode","unit",*CH),
    "ui_frame":(*BASE,"sequence","frame_token","display_device","unit","display_total_N",*CH),
    "reference":(*BASE,"force_N","instrument_id"),
    "phase":(*BASE,"phase"),
}
NAMES={"sdk_frame":"sdk_frames.csv","ui_frame":"ui_frames.csv","reference":"reference.csv","phase":"phases.csv"}
PAYLOADS={
    "sdk_frame":("sequence","frame_token","device_address","mode","unit","values"),
    "ui_frame":("sequence","frame_token","display_device","unit","display_total_N","values"),
    "reference":("force_N","instrument_id"),
    "phase":("phase",),
}


def numeric(x):
    return type(x) in (int,float) and math.isfinite(x)


def positive_text(x):
    return type(x) is str and bool(x.strip())


def plan_read(p):
    with p.open(newline="",encoding="utf-8") as f:
        records=list(csv.DictReader(f))
    index={r["trial_id"]:r for r in records}
    require(len(index)==len(records)>0 and all(positive_text(k) for k in index),"Duplicate or missing trial IDs")
    return index


def decode(event, plan, timing, tokens):
    require(type(event) is dict and event.get("kind") in FIELDS,"Unknown event type")
    kind=event["kind"]
    require(set(event)=={"kind",*BASE,*PAYLOADS[kind]},"Missing/forbidden event fields")
    trial, stamp, clock=(event[k] for k in BASE)
    require(trial in plan and type(stamp) is int and stamp>=0 and positive_text(clock),"Unknown trial or invalid monotonic clock")
    clock_key=(trial,"acquisition_clock")
    require(timing.setdefault(clock_key,clock)==clock,"One mapped common acquisition clock is mandatory per trial")
    key=(trial,kind)
    old_time,old_seq=timing.get(key,(-1,-1))
    require(stamp>old_time,"Non-increasing timestamp in stream "+kind)
    seq=event.get("sequence",old_seq)
    if kind in ("sdk_frame","ui_frame"):
        values=event["values"]
        require(type(values) is list and len(values)==60 and all(numeric(v) for v in values),"Expected 60 finite values in exported order")
        require(type(seq) is int and seq>old_seq,"Non-increasing stream sequence")
        token=event["frame_token"]
        require(token is None or positive_text(token),"Invalid source frame token")
        if token:
            typed=(trial,kind,token)
            require(typed not in tokens,"Duplicated frame token")
            tokens.add(typed)
        if kind=="sdk_frame":
            mode,unit=event["mode"],event["unit"]
            require((mode,unit) in (("adc","adc_count"),("device_force","mN"),("device_force","N")),
                    "SDK unit must be explicitly identified")
            require(event["device_address"] is None or type(event["device_address"]) is int
                    and 0<=event["device_address"]<=255,"Invalid asserted device address")
        else:
            require(event["unit"] in ("adc_count","mN","N") and positive_text(event["display_device"]),"Unknown UI provenance")
            require(event["display_total_N"] is None or numeric(event["display_total_N"]),"UI total must have a declared N export")
    elif kind=="reference":
        require(numeric(event["force_N"]) and positive_text(event["instrument_id"]),"External reference missing")
    else:
        require(event["phase"] in PHASES,"Unknown test phase")
    timing[key]=(stamp,seq)
    out={k:event[k] for k in FIELDS[kind] if k not in CH}
    if kind in ("sdk_frame","ui_frame"):
        out.update(zip(CH,event["values"]))
    return kind,out


def record(infile, plan_path, out, source_scope):
    plan=plan_read(plan_path)
    out.mkdir(parents=True,exist_ok=False)
    sinks={}
    streams=[]
    timing,tokens={},set()
    counts={k:0 for k in FIELDS}
    try:
        for kind,fields in FIELDS.items():
            handle=(out/NAMES[kind]).open("x",encoding="utf-8",newline="")
            streams.append(handle)
            writer=csv.DictWriter(handle,fieldnames=fields)
            writer.writeheader()
            sinks[kind]=writer
        with (out/"ingested_events.jsonl").open("x",encoding="utf-8") as log:
            for line in infile:
                if not line.strip():
                    continue
                event=json.loads(line)
                kind,row=decode(event,plan,timing,tokens)
                sinks[kind].writerow(row)
                log.write(line.rstrip("\r\n")+"\n")
                counts[kind]+=1
        require(sum(counts.values())>0,"Empty acquisition source")
    finally:
        for f in streams:
            f.close()
    save(out/"capture_manifest.json",dict(scope=source_scope,source_plan=str(plan_path),source_plan_sha256=sha(plan_path),
         counts=counts,hardware_opened_by_recorder=False,host_monotonic_clock_per_trial=True,
         files={p.name:sha(p) for p in sorted(out.iterdir()) if p.is_file()}))
    return counts


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input",required=True,help="Authorized exported NDJSON path, or '-' for stdin.")
    p.add_argument("--plan",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--source-scope",choices=("synthetic_test","authorized_export"),required=True)
    x=p.parse_args()
    plan=x.plan.resolve(strict=True)
    if x.input=="-":
        print(record(sys.stdin,plan,x.out.resolve(),x.source_scope))
    else:
        with Path(x.input).resolve(strict=True).open(encoding="utf-8") as f:
            print(record(f,plan,x.out.resolve(),x.source_scope))


if __name__=="__main__":
    main()
