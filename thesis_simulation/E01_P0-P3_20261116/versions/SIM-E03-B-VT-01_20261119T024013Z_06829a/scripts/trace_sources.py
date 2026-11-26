"""Bind historical detector, dynamics, and sensor configuration to this release."""
import argparse
from pathlib import Path

from study_vt import Frozen, SRC, VERSIONS, dump, read, read_rows, require

B = "datasets/SIM_E02_B"
MODEL = "models/SIM_E02_B/carton_proxy"
R = "results/SIM_E02_B"


def capture(root):
    f = Frozen()
    def frozen(tag, p):
        path = f.path(tag,p)
        return f.confirm(path)
    validation = frozen("E02B", f"{R}/multimodal_validation.json")
    package = VERSIONS / "SIM-E02-A_20261118T074737Z_40d724"
    config = f.confirm(package / "configs/abstract_tactile_v1.json")
    code = f.confirm(package / "scripts/build_observations.py")
    source = read(validation["path"])
    expected = read(package/"configs/abstract_tactile_v1.json")
    require(config["sha256"] == source["source_config_sha256"] and code["sha256"] == source["source_builder_sha256"],
            "Historic tactile configuration has changed")
    trials = {}
    detectors = {}
    for r in read(root/"results/pair_summary.json"):
        name, sid = r["name"],r["source_id"]
        if r["condition"] == "nominal":
            t = sid.split("__", 1)[1]
            base = f"{B}/physics_truth/{t}"
            conf = frozen("E02B",f"{base}/trial_config.json")
            payload = read(conf["path"])
            sealed = frozen("E02B", f"{B}/yolo_predictions/{t}/observation_seal.json")
            det = read(sealed["path"])["detector"]
            for filefield, hashfield in [("weight_path","weight_sha256"),("wrapper_path","wrapper_sha256")]:
                artifact = f.confirm(Path(det[filefield]))
                require(artifact["sha256"] == det[hashfield], "A frozen detector artifact changed")
            detectors[t] = {"seal":sealed,"detector":det}
            trials[t] = {
                "trial_config":conf,"physics_summary":frozen("E02B",f"{base}/summary.json"),
                "initial_state":frozen("E02B",f"{base}/initial_state.npz"),
                "robot_commands":frozen("E02B",f"{base}/commands.npz"),
                "rng_seed":payload.get("rng_seed"),"object_id":"CARTON_REAL_001",
                "role":"MuJoCo carton proxy with frozen appearance; older Link6 camera mount"}
        elif name.startswith("GRIP__"):
            t=sid.split("__", 1)[1]
            trials[name]={"trial_config":frozen("GRIP",f"configs/{t}.json"),"model":r["model"],
                         "archived_estimate_and_shadow_decision":frozen("GRIP",f"runs/{t}/physics/research/online_decisions.jsonl"),
                         "role":"r27 original component box and original dynamics"}
        elif name.startswith("REUSE__"):
            trials[name]={"model":r["model"],"historical_invocation":frozen("REUSE","logs/fixed_close_command.json"),
                         "role":"original fixed-close reference, conservatively grouped with GRIP"}
    depth_source=frozen("E02B",f"{B}/assumed_visual_quality/view_contact_01/assumed_local_depth_manifest.json")
    depth_config=read(depth_source["path"])
    delay_source=frozen("E02B",f"{B}/assumed_visual_quality/view_contact_01/assumed_rgbd_delay.jsonl")
    delays={v["delivery_step"]-v["source_step"] for v in read_rows(delay_source["path"]) if v["source_step"] is not None}
    require(len(delays) == 1,"Wrong archived constant delay")
    dump(root/"audit/frozen_observation_provenance.json", {
        "model":frozen("E02B",f"{MODEL}/model.xml"),
        "physics_config":frozen("E02B",f"{MODEL}/physics_config.json"),
        "appearance_config":frozen("E02B","configs/p2_formal_appearance.json"),
        "trials":trials, "detectors":detectors,"abstract_config":config,"abstract_builder":code,
        "abstract_validation":validation,"abstract_replay_conditions":{k:expected["conditions"][k]
                      for k in ("nominal","drop_burst","delay30")},
        "abstract_replay_random_seed":expected["random_seed"],
        "assumed_visual_delay":{"dt_s":.002,"delay_steps":delays.pop(),"random_seed":None,"source":delay_source},
        "assumed_local_depth":{"config":{k:v for k,v in depth_config.items() if k!="rows"},"source":depth_source},
        "E03A_feature_schema":frozen("E03A","configs/feature_schema.json"),
        "E04A_control_prior":frozen("E04A","configs/control_decision_protocol.json"),
        "online_detector_latency_observed":False,"new_detector_calls":0,"network_training_calls":0,
        "new_dynamic_trials":0,"hardware_use":False
    })


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    capture(parser.parse_args().root)
