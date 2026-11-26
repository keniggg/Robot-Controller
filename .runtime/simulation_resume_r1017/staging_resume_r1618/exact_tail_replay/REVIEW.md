# R1628 recorded tail replay — candidate, not executed

The same scene and measured perception led to a different accepted candidate.
Both scene/model.xml files have SHA256
`2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea`.
The complete replay_geometry dictionaries are identical (canonical JSON SHA256
`d7e693962c6dd55bfa361a870794e9877ca5b2641fff9448de8d97185a17d859`):
647 fused points, the same 105/542 accepted view points, registration matrix,
315 inliers, and RMSE. The initial prediction requests have identical geometry
and all four trajectory entries; only their identifiers/source stamps differ.
R1628's first candidate stops on its recorded endpoint-correction sampling
deadline. Its second candidate is selected: source 51/variant 1 instead of
R1583's source 68/variant 1. Sampled angle changes 0.3100183 to 2.6550092 degrees,
required opening 26.830185 to 26.152521 mm, and held Joint6 by 0.04141748 rad.
Final requested position changes only about 21 micrometres. This is not evidence
for a scene-height change; the original geometric checks pass both candidates.

At first actual left contact, contact height is 12.313909 mm (R1583) versus
8.647008 mm (R1628). At R1628 step 108936 the right normal is
[-0.9988652,-0.04757886,0.002137525], penetration 2.149007 mm and force 0.252943 N.
One unchanged-control 2 ms step later, step 108937 has right normal
[-0.4975033,-0.02571073,0.8670810], penetration 4.315436 mm and force 0.313479 N.
The contact position changes only 23.3 micrometres. Its original final jaw-axis
angle is 60.0333355 degrees, violating the unchanged 30-degree criterion.
The preceding angle estimate (0.13922 degrees) used the final row's jaw axis as
a proxy; exact preceding-axis reconstruction is reserved for this replay.
No exact facet/solver cause is established by these logs alone.

The existing checkpoint_hold_diagnostic provides guarded held-control dynamics,
but its preparation selects different checkpoints and its restore resets time.
The exact-restoration pattern in finger_response_diagnostic is suitable, but
that old script is bound to another experiment and three interventions. This
candidate therefore uses only their existing restoration/measurement pattern,
original controller method, CAD aperture, world checks, and contact predicate.

## Frozen scope

- R1583: initialize actual row 124322; step once to 124323 and once to 124324.
- R1628: initialize actual row 108936; step once to 108937.
- At most three mj_step calls and 30 wall seconds; no retries or search.
- Original model/assets, 140-value state/spec 8191, 2 ms step, recorded clock,
  warm start and all controls are preserved. No time reset or post-init qpos edit.
- Rebuild each original CAD aperture cache from that run's initialized frame.
- Require exact integration-state, clock, measurement, contact and tracking
  equality; no numerical tolerance. A mismatch stops all later steps/cases.
- Preserve the already active dynamic_closure_measurement_v1 policy. Both runs
  exceed the original 1 mm finger predicate in these tail rows; this remains
  reported as exceeded/measurement-only, never as strict tracking success.
- Call original world checks and loaded_opposed_contact. Final contact objects
  must equal the sealed original closure_measurement.json values exactly.
- Private physical state stays in this offline diagnostic, with no algorithm,
  planner, sensor, graph, SDK transport, network or hardware consumer.

## Preparation and launch handoff

Only the stdlib preparation script and AST parsing were executed. No physics
module was imported, no test was run and no candidate physical step was taken.
The two full source trajectory digests were checked against sealed results;
five original rows were copied byte-for-byte including LF. Model, original
frames and all scene assets are available directly and hash-verified. Nine
Python dependencies and twelve pinned MuJoCo runtime/native files match both
original source publication manifests.

Copy these exact four files together into the hash-bound workspace staging
directory: replay_tail.py, criteria.json, R1583_rows.jsonl, R1628_rows.jsonl.
The fixture paths are relative to criteria.json. The old /tmp prepare_source
reference is provenance only and is not opened during replay. Preserve the
criteria's absolute read-only references to the original SSD evidence and W.

Inside the parent's real kernel-isolated physical-owner wrapper, use:

```
/usr/bin/python3 -B <staging>/replay_tail.py --criteria <staging>/criteria.json --output <isolated-output>
```

The wrapper must supply INTEGRATED_SANDBOX=1 and SIMULATION_VALIDATION_OUTPUT
equal to the output argument, disable bytecode writes, bind the replay script
as an executable source input, and retain its normal full source/import guard.
Add the criteria and two JSONL fixture files as immutable inputs; the exact
original source/runtime and evidence bindings are enumerated in criteria.json.
Do not rerun prepare_tail_inputs.py inside the physical launch.

Expected output: tail_replay_result.json and a compact stdout summary. Exit 0
requires diagnostic_complete=true, baseline_reproduced=true,
total_physical_steps=3, case exact_matched_steps=2/1, and exact original final
contacts. R1583 final loaded_opposed_contact must be true; R1628 must be false.
Reproducing the negative case is a diagnostic match, not closure success.
All task/phase success fields remain null and complete_task_trials stays zero.
Any exact_difference, hash/layout error, guard failure or deadline is a failed
reproduction with no causal conclusion and no tolerance adjustment.

This three-step candidate cannot establish broad robustness, candidate
selection causality, long-horizon grasp stability, hardware fidelity, or a fix.
