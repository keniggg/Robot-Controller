# GEN10 supplemental handoff authority

The task disarmed its station registration before the asynchronous session ACK. GEN10's old station then emitted a typed TARGET_PROCESSING_PENDING geometry while the remote worker drained. Because the task had erased the registration, base target_geometry_cb treated the old non-executable notification as a current hard revocation. The remote session ACK is not the unknown producer's retirement: unknown clears its old registration only when it accepts the next executing measurement request.

The change retains a bounded, non-executable receipt of the old registered owner. It never restores the station record, geometry, worker ticket, contact candidate, or authority flag.

| Interval | Permitted handling | Boundary |
| --- | --- | --- |
| Before session publish | Snapshot exact old contract/proven ancestors/object, old/new session and frozen digest; validate original station and bound authority; disarm old station timer | Existing phase and session deadlines, mirrored monotonic caps |
| Publish/drain/ACK/admission | Recognize only complete same-owner pending geometry/status with an original valid contract or finite validated recovery chain | Exact target, selection, lease, phase, camera, epoch, pose/accepted feedback; no action granted |
| False object before status | Keep a finite unresolved same-source obligation, without blocking callback locks; all plan validation/commit waits for a matching typed status | Original active near-field deadline, transition/session cap; fault/stop/manual remains rejecting |
| Metadata rebind | Wait outside the plan lock, recheck under the lock, validate original frozen authority, then freeze once | A late callback in the wait-to-lock gap returns to the same wait; no action retries |
| New executing measurement | Preserve original preparation and both exact ACKs; only successful return fixes old-producer source cutoff | Cutoff is a receive-time upper bound, never source proof; full old contract still required |
| Later view/contact phases | Keep passive historical receipts, at most two prior transitions; exact registered old positive objects do not refresh latest data | No extra plan/session-phase gate when there is no unresolved message; historical receipt filtering still uses original session lifetime |
| Contact selection | The original base near-field selector uses the existing atomic bound-action guard for contact freeze; it rechecks the unchanged phase budget inside the commit | True revocation is never cleared by base freeze; expired budget never freezes |
| Failure/end/reset | Retire active transition; clear attempt history on attempt cleanup/reset | No authority resurrection |

Only geometry carries an actual producer pending envelope. Ordinary preview invalidations remain non-executable hints. Rich invalid plans retain their original revocation behavior; no new rich-plan exemption was introduced. Empty masks cannot create a station registration. Untyped/changed/future/after-cutoff geometry and unpaired false objects cannot authorize actions. A false object plus lost/first-loss/invalid status fails closed.

The original 0.8 s freshness, 5 s station identity contract, phase/session budgets, source/target/control identity, measured-pose tolerances, collision/strict checks, measurement ACKs, and motion/stop/manual behavior remain in force. Historical envelope validation is at its generation source and never refreshes these values. A slow handoff can still fail an original freshness or deadline gate. Offline callback tests do not certify a hardware grasp or change any path/motion authorization.

GEN10 actual evidence: notification source 1791810680144881010; offered parent source 1791810679343722343, after session publish 1791810679307444334. Its sole pre-failure invalidation was typed TARGET_PROCESSING_PENDING. Later TARGET_LOST records followed failure and are not the initiating fault. Original evidence is retained in the external session gen10_analysis/authority_revocation_independent/closed_events.json.
