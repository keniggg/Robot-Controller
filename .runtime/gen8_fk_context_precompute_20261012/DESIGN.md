# Request-local endpoint support precomputation

The GEN8 profile repeatedly reconstructs the same 24 local CAD corners,
normalizes the same support plane, validates the same error box and computes
the same global motion radii and second-order Taylor allowance. These terms
depend on the frozen model, gripper opening, plane and error contract, not the
optimizer's joint proposal.

`PreparedEndpointSupportBound` snapshots those inputs for one invocation of
`generate_reachable_observation_views`. It preserves the exact original
arithmetic order for every variable term: FK and joint-limit validation,
joint-axis/origin traversal, all 24 corner positions and gradients, first-order
error allowance, complete Taylor remainder and minimum-clearance comparison.
Preparation runs between the existing `remaining()` calls after the original
budget starts. There is no cross-request cache or memoization of joint results.

Only the solver's inequality evaluator uses this prepared callable. Every
complete endpoint acceptance still invokes the unchanged
`observation_endpoint_support_bound` and all original CAD, working-volume,
arrival, measured-support, source, baseline and side-evidence gates. The
physical-corner construction in the inequalities remains unchanged: its
floating-point operation order is deliberately preserved.

No deadline, 96-iteration setting, candidate/tier policy, margin, collision
sample or error bound changes. No ROS call or motion is part of this patch.
The shared robot/path-guard implementation and SerialUrdfFk are unchanged.

Offline GEN8 evidence is stored directly on SanStand under the current
session's `gen8_analysis/fk_context_precompute/`. The original/candidate bound
reports agree exactly for 141 seed/random/limit configurations. All constraint
vectors and objective values agree exactly for four tier attempts with 24
controlled probes each. Real-clock trials keep the original two-second budget;
offline performance does not establish a hard real-time guarantee or a safe
complete path.

Maintenance risk: the prepared proposal formula mirrors the shared original
gate. Independent exact-equivalence and gate-rejection tests must accompany
future changes to either implementation. The final gate is recomputed rather
than trusting the prepared result.
