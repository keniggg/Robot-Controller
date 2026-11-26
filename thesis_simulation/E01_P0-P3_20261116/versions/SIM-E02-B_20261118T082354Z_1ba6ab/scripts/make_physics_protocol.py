"""Declare bounded pilot and final SIM-E02-B physics protocols."""
from datetime import datetime,timezone
from pathlib import Path
import argparse
import hashlib
import json

DT = .002
A_ARM = [-1.8607186957052828,.3390097541227267,-.11351457830353745,-.010737865515199488,-.3712233506683252,-.006135923151542565]
A_XYZ = [-.10774454,-.35981311,.00625]
A_QUAT = [.39502887597476455,0.,0.,.9186687036936189]


def contact(trial, x, seed, start=7750, observe=150, dwell=240, close_speed=None,
            y=0., yaw=0., release=None):
    spec = dict(trial_id=trial,condition_id=trial,profile="contact",rng_seed=seed,
                object_offset_xyz_m=[x,y,0.],object_yaw_delta_deg=yaw,approach_source_start_index=start,
                observe_steps=observe,pregrasp_dwell_steps=dwell,hold_steps=410,close_profile="frozen")
    if close_speed is not None:
        spec.update(close_profile="linear", close_speed_m_s=close_speed)
    if release:
        spec["release"]=release
    return spec


def observation(trial, seed, waypoints):
    return dict(trial_id=trial,condition_id=trial,profile="observation",rng_seed=seed,
                arm_initial_rad=A_ARM,object_initial_xyz_m=A_XYZ,object_initial_quat_wxyz=A_QUAT,
                observe_steps=200,waypoints=[dict(delta_rad=delta,steps=n,hold_steps=h) for delta,n,h in waypoints],
                pose_source="CARTON-01 A preserved camera registration; level carton proxy at same XY")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--set",choices=("pilot","refine","final","final_vision"),required=True)
    a=p.parse_args()
    release = dict(open_gap_m=.038,open_speed_m_s=.028,dwell_steps=180,close_speed_m_s=.022,post_hold_steps=410)
    first_view = [([.06,0.,0.,0.,0.,0.],425,40), ([-.06,0.,0.,0.,0.,0.],620,40), ([0.,0.,0.,0.,0.,0.],415,65)]
    second_view = [([0.,.035,-.035,0.,0.,0.],475,75),([0.,-.025,.025,0.,0.,0.],600,75),([0.,0.,0.,0.,0.,0.],400,60)]
    clipped_view = [([.30,0.,0.,0.,0.,0.],650,95),([.47,0.,0.,0.,0.,0.],500,100),
                    ([0.,0.,0.,0.,0.,0.],900,100)]
    if a.set=="pilot":
        trials = [contact(f"p_x{i:02}", x, 51701+i) for i,x in enumerate(
                    [-.007,-.004,-.003,-.002,-.001,0.,.002,.004])]
        trials += [contact("p_release",-.004,51710,close_speed=.031,release=release),
                   observation("p_view_a",51711,first_view)]
    elif a.set=="refine":
        trials = [contact(f"p2_n{i:02}", x, 51801+i) for i,x in enumerate([-.0018,-.00165,-.0015])]
        trials += [contact("p2_long_left",.008,51804,start=7610,observe=235,dwell=292,close_speed=.017),
                   contact("p2_long_right",-.009,51805,start=7900,observe=206,dwell=235,close_speed=.017),
                   observation("p2_view_clip",51806,clipped_view)]
    elif a.set=="final_vision":
        contact_view = observation("view_contact_01",51911,[first_view[0],
            ([0.,0.,0.,0.,0.,0.],425,70)])
        contact_view.update(profile="contact_view",
            approach_arm_high_rad=[-1.8620560790613008,-.6602720404740067,1.1780053005761593,.005171954620757767,-1.1583184922458762,1.0105026277656064],
            approach_arm_grasp_rad=[-1.8620476065466467,-.7155841313736523,1.1558883356860161,.0048169549607490975,-1.080892927512332,1.011317480570731],
            approach_high_steps=2725,approach_descent_steps=425,
            pregrasp_dwell_steps=335,close_speed_m_s=.019,hold_steps=413)
        trials = [observation("view_a_01",51908,first_view),
                  observation("view_a_02",51909,second_view),
                  observation("view_clip_01",51910,clipped_view),contact_view]
    else:
        right_release = dict(open_gap_m=.038,open_speed_m_s=.028,dwell_steps=180,
                             close_speed_m_s=.022,post_hold_steps=410)
        left_release = dict(open_gap_m=.035,open_speed_m_s=.025,dwell_steps=225,
                            close_speed_m_s=.021,post_hold_steps=410)
        trials = [
            contact("left_01",.008,51901,start=7610,observe=235,dwell=292,close_speed=.017),
            contact("left_02",.006,51902,start=7730,observe=200,dwell=275,close_speed=.020,y=.0005,yaw=.5),
            contact("right_01",-.009,51903,start=7900,observe=206,dwell=235,close_speed=.017),
            contact("right_02",-.007,51904,start=7650,observe=280,dwell=260,close_speed=.019,y=-.0005,yaw=-.5),
            contact("near_01",-.0018,51905),
            contact("loss_right_01",-.004,51906,close_speed=.031,release=right_release),
            contact("loss_left_01",.004,51907,start=7790,observe=260,dwell=340,close_speed=.026,release=left_release),
        ]
    if not trials:
        raise ValueError("No frozen candidates for stage")
    config = dict(schema_version=1,pilot=a.set in ("pilot","refine"),stage=a.set,frozen_utc=datetime.now(timezone.utc).isoformat(),
                  trial_seed_convention="independent reserved deterministic initialization IDs; simulator and setpoints do not draw random numbers",
                  physical_model_grade="assumed",
                  time_domain="MuJoCo simulation time in seconds from independent step zero",
                  near_simultaneous_max_s=.020,
                  release_assessment="after established bilateral, first return to zero side forces during release followed by positive force during reclose",
                  step_limit_per_trial=6000,simulation_dt_s=DT,regular_camera_nominal_hz=15,
                  protections="frozen joint, collision, object motion, opening and pregrasp guards preserved",
                  trials=trials)
    if a.set.startswith("final"):
        evidence = a.out.parent.parent/"results/SIM_E02_B"
        config["pilot_inputs"]=[dict(relative_path=str(p.relative_to(a.out.parent.parent)),
                                     sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                                for p in (evidence/"p1_pilot_coverage.json",evidence/"p1_refine_coverage.json")]
        config["choice_rule"]=("Frozen after bounded guard-screened offsets. Retain pilot deterministic reproductions "
            "for the strongest established conditions, plus prespecified nearby independent offsets/speeds, a second release trajectory "
            "and two different reopen/reclose schedules. All pilot runs excluded from formal partitions.")
    if a.set=="final_vision":
        config["choice_rule"]=("Bounded independent A-based wrist sweeps plus one predeclared A-world contact candidate. "
            "Original wrist mounting, collision model and grasp guards are unchanged. Arm waypoints were solved and statically checked "
            "from the recorded CARTON-01 A pose using target initialization only. Frozen assessments may use an assumed render-only appearance "
            "if declared independently before image rendering.")
    with a.out.open("x",encoding="utf-8") as f:
        json.dump(config,f,indent=2)
        f.write("\n")
    digest=hashlib.sha256(a.out.read_bytes()).hexdigest()
    with a.out.with_suffix(".sha256").open("x",encoding="utf-8") as f:
        f.write(f"{digest}  {a.out.name}\n")


if __name__=="__main__":
    main()
