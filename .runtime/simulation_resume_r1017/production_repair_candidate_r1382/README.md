# Candidate: live mapped-contact geometry baseline

This candidate has not been applied, deployed, or accepted on hardware. The
formal `src`, simulation sources, configuration, models and old evidence are
unchanged. The patch targets the actual inherited contact-linear mixin, not
the `motion_gateway_node.py` script body.

The original continuous geometry validator requires a completed, stationary
controller hold and constructs the Noetic bridge from that hold. Two mapped
contact callsites instead supplied the retimed path's first point, whose
acceleration may legitimately be nonzero. The candidate obtains the hold from
the existing `_observation_reference_for_domain` provider in the physical and
wire domains respectively; it does not edit the path or zero derivatives.

Only an already captured mapped episode uses the new helper. When mapping is
not active, the original point-0 baseline is retained exactly. Its legacy
baseline semantics remain unresolved by this patch. No absent model is
replaced with zero bias or manufactured stationary evidence.

The helper retains source-bias validation, complete source-sample and path
fingerprints, episode/model identity, and the original 1e-9 start-position
contract. For both domains, it also checks the live control epoch, active
lease's model digest, and lease identity before and after the provider read.
The existing provider is called once and its rejection is propagated; its
freshness, completed-write provenance and derivative checks remain original.
The caller's original context, full geometry, collision, tolerance, deadline,
final source/owner and submission checks remain in place. The helper grants
no execution authority and performs no clock, ROS transport or device I/O of
its own; the provider still reads its normal live-reference provenance.

The production patch is `production_candidate.patch`. It adds one robot helper,
one import and changes only the final baseline argument at the nominal and
shifted geometry calls, conditional on `mapped is not None`. No threshold,
configuration, trajectory derivative or cached execution path is changed.

## Verification entry (not executed by this preparation)

Freeze a new candidate manifest containing the candidate source, plugin,
runner, test file and unchanged source-bound test fixtures, then use the
existing `run_isolated` with one of:

```
<absolute-candidate-root>/run_targeted.py --group helper
<absolute-candidate-root>/run_targeted.py --group consumers
```

The runner loads `candidate_plugin.py` before pytest collection. The plugin
prepends only the candidate robot-module directory to the existing package
path, checks the actual imported file identities, and writes a separate import
receipt to the isolated output. It never rewrites production modules on disk.
All logs, basetemp, JUnit and the import receipt belong to the caller's new,
verified SSD output. Keep groups separate and inventory their exact case IDs.

The helper group has 83 expected cases, reusing existing source-bound fixtures
and real domain/typed-lease/completed-gateway methods with injected transports.
It covers mapped positive paths, nonzero retimed derivatives, live moving or
unavailable references, physical/wire epoch and owner races, unchanged inputs,
original 1e-9 semantics, and the untouched legacy route. Consumers are eight
unchanged original test files; their exact collected count is determined by
actual pytest execution. No tests, ROS nodes, services or physics were run to
prepare this candidate; AST and a reversible source-edit check are separate.

This does not claim repair of any historical real-robot failure. The required
historical live completed-reference provider snapshot was not recorded. The
11 retained historical cases do not establish this linear-stage cause.
Previously passing MuJoCo source1341 task results do not qualify this changed
production source; source-bound regression and any later physical qualification
must be recorded separately. The new wire-domain binding checks also need the
new directed counterexamples and consumer results before integration.
