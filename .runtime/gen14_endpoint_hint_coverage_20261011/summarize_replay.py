import json,hashlib,collections,tempfile,sys
from pathlib import Path
from _pytest.monkeypatch import MonkeyPatch
from test_recorded_endpoint_hint_coverage import recorded_context, configured, FIXTURE
s=Path(__file__).resolve().parent
with MonkeyPatch().context() as mp:
 c=configured.__wrapped__(mp)
 n,p,v,r,d,calls,w,clock=recorded_context(c,mp,Path(tempfile.mkdtemp()))
 ordered=tuple(n._order_unknown_observation_checks(v))
 indices=[i for i,_ in calls]
 old=[row["candidate_index"] for row in d["rows"] if row["metrics"]["endpoint_ik_hint"]]
 def summary(indices):
  return dict(count=len(indices),tilts=dict(collections.Counter(round(d["rows"][i]["camera_tilt_offset_deg"],3) for i in indices)),distances_mm=dict(collections.Counter(round(d["rows"][i]["camera_target_distance_m"]*1000,3) for i in indices)),indices=indices)
 report=dict(fixture_sha256=hashlib.sha256(FIXTURE.read_bytes()).hexdigest(),recorded_query_summary=summary(old),new_actual_callback_query_summary=summary(indices),new_policy=r["unknown_observation_scheduling"]["endpoint_ik_search_hint"],limitations=["All service replies controlled NO_IK_SOLUTION; no live reachability or motion claim", "Actual production hint and outer ordering callbacks; original frozen information/support metrics replayed", "No pose, constraint, source freshness, collision or path gate changed"])
 out=Path(sys.argv[1]);assert not out.exists();out.write_text(json.dumps(report,indent=2)+"\n")
 print(json.dumps(dict(path=str(out),new_tilts=report["new_actual_callback_query_summary"]["tilts"],first12=indices[:12])))
