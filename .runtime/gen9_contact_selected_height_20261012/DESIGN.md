# GEN9 selected contact height reconstruction

GEN9 request 40 found a fully checked same-source height placement at
1791808341.288757. The selected original plan was
`f0f4ad2595773b3b93d68c10`; applying +0.0017375059905585365 m along its frozen
support normal produced `856d418df04c64491bb1c8cd`. Rebuilding for the next
consumer started again from the original runtime family, rejected it again,
then accepted the same placement at 1791808349.074856. The 7.786099 s interval
is the repeated build's observed duration, not an exclusive RPC profile.
The second accepted proposal already used the existing gateway prediction
cache, which still reacquires and checks live feedback and context.

The subsequent recorded simulation consumed 7.605773 s and returned after
the unchanged 90 s phase deadline. Under the current original close/hold-only
policy, its bilateral closure evidence passes and its failed diagnostic lift
does not reject the grasp. The expired phase still correctly prevents late
publication. This patch does not reinterpret the historical late response.

The change keeps a request-local **geometry recipe**, not a strict result.
It binds the exact original ROS plan (including source stamp, contact and
registration data), the same prepared object, request/generation/target epoch,
invalidation generation, phase ID and deadline, and current CAD/opening/height
evidence/registration policy. A missing or changed binding discards the hint.

On the next build, the original proposal generator reconstructs the selected
index and requires its exact normal displacement to match. The original
registration displacement bound, registered geometry gate, frozen contact
evidence, height margin, necessary collision test and full contact sequence
service run again. Current ticket/phase checks and the service's fresh
SDK/encoder, epoch, selection, model, configuration and scene checks remain.
The final plan is mutated only after this new successful check. Original
runtime sequence/grasp pose remain unchanged, so the displacement does not
accumulate across simulation and publication builds.

If the preferred geometry fails, the ordinary original family and remaining
bounded placements remain available. Its already evaluated index is excluded
from that fallback, keeping at most the original four full checks: one original
family plus three finite height proposals. A failed build drops the old recipe;
a successful remaining proposal replaces it. No deadline, iteration, collision
sampling, registration, height margin, simulation threshold or execution gate
changes. Cancellation still propagates.

The actual mode MRO also overrides the height-retry method. Its signature now
accepts and forwards the recipe and skipped-index arguments only after its
unchanged measured-view yield/defer decision. With neither option, its original
five-position parent call remains. The complete three-consumer test caught this
integration requirement before installation; the base-class tests alone did not.

GEN4's 60 s contact execution compute guard is downstream of candidate
publication and was not reached by this trial. Candidate prechecks here retain
their own `min(requested_deadline, now + 15 s)` ROS and monotonic budgets; the
outer near-field phase and publication reserve remain unchanged. This change
removes a known redundant rejected-family search; it does not guarantee success
under every runtime load or authorize physical motion.

Evidence is sealed under the session's `gen9_analysis/height_margin_rebuild/`,
`gen9_analysis/termination_and_fk_second_view_review.json`, and
`gen9_analysis/current_original_simulation_gate/result.json`. Candidate tests
exercise repeated builds, changed bindings, bounded failure fallback,
cancellation, deadline rejection, and repeated calls to the real fresh-contact
service adapter using inert responses. Runtime verification remains separate.
