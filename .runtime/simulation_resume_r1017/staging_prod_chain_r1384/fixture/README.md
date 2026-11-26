# Dynamic mapped-handler test draft

This directory is an unexecuted draft. It does not alter frozen candidate1382,
formal production source, simulation source or old evidence. The parent must
review, freeze a new source manifest, and run it with the existing candidate
import plugin inside `run_isolated` before reporting any test outcome.

The proposed nine cases add a dynamic composition missing from the previous
441 checks: the actual candidate `_handle_contact_linear` is called once with
`execute=False`, then with `execute=True`; the real `MappedContactEpisode`
captures/retains its source and original deadlines, and the original
`validate_observation_trajectory` performs its CAD continuous geometry checks.
The enhanced version also executes the actual `_pregrasp_context`,
`_validate_pregrasp_context`, `_require_live_observation_task`,
`_fresh_actuation_status` and `_pregrasp_still_authorized` methods. Parameters,
task connection/state and actuation-status packets are constructed at their
input boundary; no mock returns a preapproved contact context. Actual
admission constructs a new context and its unchanged original deadline.
The gateway's actual `_observation_reference_for_domain` and actual JTC
`_observation_controller_hold` fallback inspect injected controller messages,
freshness, zero derivatives and completed-hold evidence. A nonzero retimed
first-point acceleration remains unchanged. Real geometry audits are required
to meet their original 3 mm clearance. Moving/stale/epoch/owner-change inputs
must be refused; cache re-use and the two legacy entry points are also covered.

Boundaries stay explicit: the Cartesian planner, whole-arm collision-service
count, controller startup/synchronization, planning-scene service digest and
final execution transport are injected test boundaries. There is no native
MoveIt/FCL/JTC action, no typed transaction submission, no physical stepping
and no hardware. The injected final execution must produce the original
episode's `no_motion_submitted=True`, `release_verified=False` and empty
submissions. This is stronger handler/geometry composition evidence, not
complete physical or hardware-chain acceptance. The real SDK/typed provider
branch already has separate 1382 directed checks; it is not silently supplied
by the fallback provider path in this draft.
The already-qualified observation session is a constructed input using the
existing session callback boundary; full multi-node observation qualification
is not replayed here. Its identity, outer deadlines and current context/model
are still checked by the actual `MappedContactEpisode` methods.

The geometry path and unknown-object contact scene come from the existing
`contact_following_20260925.json` fixture via its original `gateway_case`.
Only row 1 is used for the mapped path: its SDK source is already on the exact
hardware lattice. It is neither quantized nor moved to obtain a pass. Source
window/controller packets and outer authority are explicitly constructed
test inputs tied to the fixture's original plan stamp, not asserted as new
historical messages or controller execution.

Expected runtime dependencies: unchanged original test package/conftest,
`test_contact_linear_compensation`, its existing imported fixtures, generated
Noetic message classes, and the candidate's two robot modules. The parent
should add this test file to the same source-bound candidate plugin/runner
mechanism; no new dependency or service is needed.

The failure reviewed as R1052 is task R1050 (avoid confusing review and task
numbers). Its separate source-bound replay is already described by
`C/contact_baseline_plan_r1060/criteria.json`, SHA256
`d4d443143cf524c3a26ac50e653283bd3cc103f0aa83bc4c66afaa179d38a166`.
The frozen world/query paths are
`C/link_r1048/experiments/gpu_render_task_r1050/physics/round_00/results.json`
and `.../production_graph/native_moveit/queries.jsonl`. Sequence 8739 is the
retimed nominal trajectory, exact serialized SHA256
`9783e174d05e13b74edd85d78c086737642e6760b6864aafe8a2e5fdb9a279c6`.
`C/contact_baseline_inputs_r1061/` contains the extracted authentic
`controller_state.bin`, `controller_binding.json`, `contact_plan.bin` and
`contact_plan_binding.json`. Existing `B/replay_contact_baseline_r1062.py`
and `C/contact_baseline_checks_r1066` retain the bounded geometry comparison.
Those old outputs must not be renamed as this new candidate's handler run: the provider's internal
completed-command ownership snapshot was not serialized in the old trace.
Observed controller messages cannot manufacture that missing authority.
