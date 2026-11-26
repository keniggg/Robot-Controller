# GEN15 timestamp identity audit

The original R3 grasp remains a failure. Its immutable phase wire has start
`1791880763644008874` and deadline `1791880853639396667` nanoseconds. The old
task setter stores `float(start_ns)*1e-9` (`1791880763.644009`), while the later
qualified-phase owner check compares `Time.to_sec()` (`1791880763.6440089`).
Those are adjacent IEEE-754 values, differing by 238.4185791015625 ns. The
phase did not expire: the subsequent failure was about 89.59 seconds before
its original deadline. Original wire and code evidence are bound by
`verification/gen15_qualified_owner_diagnosis/result.json`.

The setter now derives both second caches from the final ROS message and
retains separate exact integer start/deadline caches. Qualified reuse keeps
every existing request, ACK, selection, lease, session, frozen-message,
plan, activity, phase-id, ROS deadline and monotonic deadline check. It also
requires exact equality between both integer caches and the published wire.
No epsilon, renewal, additional acquisition, or physical admission is added.
All original wire deadline arithmetic and caps remain unchanged.

The observed-contact reader previously reconstructed deadline nanoseconds
from floating seconds. This is a distinct potential defect, not an additional
observed R3 failure: the exact R3 deadline happens to round-trip, but its legal
neighbor `1791880853639396668` round-trips to `1791880853639396667`. The reader
now checks exact integer caches and canonical second caches, including start
identity. Missing caches, real 1 ns changes and real expiration still reject.

The same-class audit found the task station-compute check at
`station_compute_wait_task.py:573` already compares seconds with the final
message's `to_sec()`, in addition to exact wire start/deadline contract checks.
Canonicalizing the writer also fixes its ordinary float-budget path, where
`Time.from_sec(deadline)` quantizes the published timestamp. Producer/remote
contract checks use integer phase fields. The remote reached-contact audit
context stores the received start/deadline nanoseconds directly. Other remote
float conversions are scheduling, frame age, or budget arithmetic rather
than the reproduced cached-message equality predicate; they are unchanged.

The existing observed-contact test fixture constructs a node with `__new__`
and assigns a phase manually. Its only change is to supply the three new
cache values that the real setter writes. Original negative cases remain;
new independent tests explicitly delete or alter caches and phase fields.

The fixed nine-file candidate regression passes 370 tests, including 121
independent epoch and owner cases, 20 author precision cases, original
qualified/contact/station/measurement cases and six root-authored recorder
finalization tests. It verifies that both production modules actually loaded
from this candidate and the 904 original installed sources stayed unchanged.
Recorded R3 continuation replay independently reproduces the old failure and
passes the candidate through real CAD/range checks and the actual second
qualified-phase call. These checks are offline software evidence, not a
physical grasp success assertion.
