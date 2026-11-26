"""Run offline: python3 -B tests/measurement_cases.py [--receipt NEW_PATH]."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"source"))
from measurement import Recorder
from measurement_geometry import MaterialSurface,state_digest


def sha(x): return hashlib.sha256(x.encode()).hexdigest()


IDS={k:sha(k) for k in ("model_hash","scene_hash","path_hash","source_state_hash")}
IDS["trial_id"]="synthetic_test"
SURF=MaterialSurface([[0.,0.,0.],[.1,0.,0.],[0.,.1,0.]])
QR=[0.]*6+[-.025,.025]
DZ=[0.]*8


def rec(): return Recorder(IDS,"fixture:simulation","fixture:monotonic",surface=SURF,clearance_set_hash=sha("SYNTHETIC PAIRS"))


def geom(k,q,c=.02):
    angle=k*math.pi/2
    return dict(source_step=k,**{n:IDS[n] for n in ["scene_hash","model_hash"]},
        q8_sha256=state_digest(q),mesh_hash=SURF.hash,ee_point="Link6 body origin",ee_world_m=[.001*k,0,0],
        translation_m=[0.,0.,0.],rotation=[[math.cos(angle),-math.sin(angle),0],
        [math.sin(angle),math.cos(angle),0],[0,0,1]],clearance=dict(minimum_m=c,pair=["Link8","synthetic_wall"],
        full_coverage=True,source_step=k,q8_sha256=state_digest(q),model_hash=IDS["model_hash"],
        scene_hash=IDS["scene_hash"],required_set_sha256=sha("SYNTHETIC PAIRS")))


def sample(r,k,g=True,valid=True,c=.02):
    q=QR.copy()
    q[0]+=.001*k
    q[6]+=.0002*min(k,1)
    q[7]-=.0001*min(k,1)
    r.append(k,2_000_000*k,4_000_000*k+600,9,QR,q if valid else None,DZ,DZ if valid else None,
        "synthetic_owner",True,geometry=geom(k,q,c) if g and valid else None,feedback_valid=valid,stop_id="S")


def events(r,omit=()):
    for nm,k,dt in [("stop_request",0,100),("stop_accept",0,200),("reference_freeze",0,350),
                     ("arm_settled",1,700),("finger_settled",2,700),("all_settled",2,701),
                     ("hold_start",2,702),("hold_end",3,700)]:
        if nm not in omit:
            r.write_event(nm,k,k*2_000_000,k*4_000_000+dt,"S")


class Metrics(unittest.TestCase):
    def test_separate_clocks_geometric_metrics_and_hold(self):
        r=rec()
        for k in range(4): sample(r,k,c=.02-.002*k)
        events(r)
        out=r.summarize()["stops"][0]
        self.assertEqual(out["intervals"]["request_to_accept"],dict(status="OBSERVED",wall_ns=100,sim_ns=0))
        self.assertEqual(out["intervals"]["freeze_to_finger_settled"]["wall_ns"],8_000_350)
        self.assertEqual(out["intervals"]["freeze_to_finger_settled"]["sim_ns"],4_000_000)
        a=out["freeze_to_settled_travel"]
        self.assertAlmostEqual(a["link8_surface_max_from_start_m"],.2)
        self.assertAlmostEqual(a["ee_max_from_start_m"],.002)
        self.assertAlmostEqual(a["max_simultaneous_joint_aperture_shrink_m"],.0003)
        self.assertIsNone(a["pad_net_gap_m"])
        self.assertEqual(a["closest_collision_pair"],["Link8","synthetic_wall"])
        self.assertEqual(a["clearance_step"],2)
        self.assertAlmostEqual(out["hold_drift"]["arm_max_abs_rad"][0],.001)

    def test_interval_rejects_missing_feedback(self):
        r=rec(); sample(r,0); sample(r,2); events(r)
        self.assertEqual(r.summarize()["stops"][0]["freeze_to_settled_travel"]["status"],"UNKNOWN")

    def test_invalid_sample_not_zero(self):
        r=rec(); sample(r,0); sample(r,1,valid=False); sample(r,2); events(r)
        self.assertEqual(r.summarize()["stops"][0]["freeze_to_settled_travel"]["reason"],"incomplete_feedback_interval")

    def test_unsettled_hold_missing(self):
        r=rec(); sample(r,0); events(r,("all_settled","finger_settled","hold_start","hold_end"))
        r.write_event("fault",3,6_000_000,12_001_000,"S")
        out=r.summarize()["stops"][0]
        self.assertTrue(out["fault_observed"])
        self.assertEqual(out["freeze_to_settled_travel"]["status"],"UNKNOWN")
        self.assertIsNone(out["intervals"]["freeze_to_finger_settled"]["wall_ns"])

    def test_partial_clearance_and_unavailable_fk(self):
        r=rec(); sample(r,0); sample(r,1,g=False); sample(r,2); events(r)
        a=r.summarize()["stops"][0]["freeze_to_settled_travel"]
        self.assertIsNone(a["minimum_clearance_m"])
        self.assertIsNone(a["ee_max_from_start_m"])
        r=rec()
        for k in range(3):
            g=geom(k,QR);g["clearance"]["full_coverage"]=k!=1
            r.append(k,k*2_000_000,k,2,QR,QR,DZ,DZ,"owner",True,geometry=g)
        events(r)
        a=r.summarize()["stops"][0]["freeze_to_settled_travel"]
        self.assertIsNone(a["minimum_clearance_m"]);self.assertAlmostEqual(a["link8_surface_max_from_start_m"],.2)

    def test_foreign_model_state_and_rotation(self):
        for bad,val in [("model_hash",sha("other")),("q8_sha256",sha("other")),("source_step",1),
                        ("rotation",[[1,1,0],[0,1,0],[0,0,1]])]:
            r=rec();g=geom(0,QR);g[bad]=val
            with self.assertRaises(ValueError): r.append(0,0,10,0,QR,QR,DZ,DZ,"O",True,geometry=g)

    def test_clock_identity_integrity(self):
        r=rec();sample(r,0)
        with self.assertRaises(ValueError): r.append(1,50,1,0,QR,QR,DZ,DZ,"O",True)
        with self.assertRaises(ValueError): sample(r,0)
        with self.assertRaises(ValueError): Recorder(IDS,"common","common")
        with self.assertRaises(ValueError): r.ingest_owner(dict(IDS,trial_id="foreign"))

    def test_native_owner_schema(self):
        r=rec()
        base=dict(**IDS,source_step=0,sim_time_ns=0,wall_time_ns=200,event="feedback",q_reference8=QR,
                  reference_index=1,arm_index=1,finger_index=1,reference_owner="O",stop_latched=False,
                  q_actual8=QR,dq_actual8=DZ,dq_reference8=DZ)
        r.ingest_owner(base)
        self.assertEqual(r.samples[0]["left_finger_actual"],-.025)
        self.assertIsNone(r.samples[0]["minimum_clearance"])
        r.ingest_owner(dict(base,event="stop_request",stop_id="S",wall_time_ns=201))
        self.assertEqual(r.summarize()["stops"][0]["freeze_to_settled_travel"]["status"],"UNKNOWN")

    def test_export_exclusive(self):
        r=rec();sample(r,0);events(r)
        with tempfile.TemporaryDirectory() as t:
            p=Path(t)/"sample";r.write(p)
            self.assertEqual(json.loads((p/"feedback.jsonl").read_text())["q_actual8"],QR)
            with self.assertRaises(FileExistsError):r.write(p)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--receipt",type=Path)
    args=parser.parse_args()
    result=unittest.TestResult()
    names=unittest.defaultTestLoader.getTestCaseNames(Metrics)
    rows=[]
    for name in names:
        before=len(result.errors)+len(result.failures)
        Metrics(name).run(result)
        rows.append(dict(test=name,status="PASS" if len(result.errors)+len(result.failures)==before else "FAIL"))
    output=dict(kind="deterministic software test",tests=rows,count=result.testsRun,
                errors=[msg for _,msg in result.errors+result.failures])
    print(json.dumps(output,indent=2))
    if args.receipt:
        with args.receipt.open("x") as out:json.dump(output,out,indent=2)
    sys.exit(not result.wasSuccessful())
