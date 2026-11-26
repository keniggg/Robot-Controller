# Prediction sampler clock qualification

This preparation stages one simulation factor. The two-second stationary sampling limit inside detached prediction follows completed prediction steps. The production sampler method, 300 ms stationary window, 50 ms polling, two-second motion bound, original prediction watchdog and parent physical application deadline keep their existing values and checks.

`PREPARATION.json` binds the R1621 source, the six recorded-input cases and separate R1643 host attestation, the R1523 nominal qualification and the three staged source changes. `before` holds exact original bytes for rollback, while `after` holds exact candidate bytes. The candidate sampler file is byte-identical to the source used by the six cases. The three live canonical files and existing experiment records are still untouched.

The selected qualification envelope carries `stationary_sampler_clock_policy=actual_detached_prediction_steps`. A qualified prediction using this envelope requires the same-request parent `Reader` already used in source-time functional mode. The default envelope and default sampler continue to use host monotonic time. The standalone qualification entry has its existing 40-second real-time prediction deadline and can select the candidate without a live parent.

## One explicit isolated run

Only the experiment owner selects the candidate and executes it. Ensure no other run requires the canonical sources. Verify the three canonical files match their `before` hashes, then apply only their exact staged `after` bytes. Keep the original archives. Preserve both source manifests so checks for older trials can resolve their original bytes.

Use `qualify_detached_sampler.py plan` with the exact preparation SHA256 to display the frozen invocation. The run uses the same preparation SHA256 and explicitly selects the derivative manifest and a fresh direct child of the registered experiment campaign on SSD. The manifest may be copied from `source_manifest_sampler_plan.json` without changing its bytes.

```sh
python3 -B "$STAGED_WIRING/qualify_detached_sampler.py" run \
  --expected-preparation-sha256 b9cb37e929d578260e25f29aa6717ff8d6df79ed5d062858f4700a0533ae591c \
  --source-manifest "$STAGED_WIRING/source_manifest_sampler_plan.json" \
  --output "$CAMPAIGN/prediction_sampler_clock_qualification_r1650"
```

The wrapper checks the active resume, SSD identity, minimum available resources and unchanged source hashes. One network-isolated worker uses the original positive, repeat, collision and no-contact inputs, plus three protocol negatives. The four archived reference traces must match all physical samples apart from measured step CPU time, final states, counts and verdicts. Both actual stationary holds must show the selected clock at the original bound for positive, repeat and no-contact cases. Stale, future and invalid source requests must take zero physical steps. A mismatch leaves the derivative unqualified, with no automatic retry.

Only a passing kernel/source/import audit and ordinary `closure_phase seal` produce an acceptance envelope for this source binding. This qualifies detached prediction. A complete supplemental-view-to-loaded-closure trial, real-time transport, and lift or hardware remain separate.

If the owner reverts the canonical change, verify the live files still match their `after` digests first and restore the exact `before` bytes. Keep any qualification and transition evidence under their original names. The frozen preparation applies to the R1621 baseline. A later accepted observer successor would need a newly declared source-manifest transition for a combined run.
