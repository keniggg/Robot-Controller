# R1628 shutdown: evidence and bounded next measurement

The observed 15 seconds cover the complete close RPC, not just the final JSON writer. The real parent measured 15.133452751 seconds including failure evidence collection; the latter reported 0.056197899 seconds. The close request has no payload. Its send timestamp and the child's intake timestamp were not retained, so exact scheduling/transport delay cannot be reconstructed.

The same-source path is: parent `_call('close', timeout=15.)` → child reads and validates request → `ProductionSensorGraph.close` writes thread/planner/pre-shutdown snapshots → cancels GPU/native work → closes perception → closes the async bus, its workers/executor and production shutdown callbacks → restores adapters and closes diagnostics → closes six observation workers in parallel → closes the twin worker, virtual execution, feedback driver and native planner → serializes final graph summary → builds a response snapshot/status → sends the close reply. All of that consumes the original parent wall deadline. `child_results.json`, writer drain and interpreter exit follow the reply; the parent has a separate existing 3-second exit wait. Source time does not extend these host wall waits.

Relative filesystem modification times (not monotonic function timings) give this order after the initial thread snapshot:

| Marker | Approximate elapsed seconds |
| --- | ---: |
| Initial thread snapshot | 0.000 |
| Pre-shutdown snapshot | 0.580 |
| Perception child results | 3.340 |
| Perception parent results | 5.816 |
| Graph task clock / diagnostic results | 5.892 / 5.900 |
| Six direction child results | 6.224–6.288 |
| Six direction import audits | 8.604–9.040 |
| Six direction parent results | 11.964–12.004 |
| Twin parent results / execution results | 13.596 / 13.600 |
| Native planner process result | 14.528 |
| Timeout signal-thread stack | 14.936 |

All six direction parent records explicitly contain `TimeoutExpired(..., 6.0)` and return code `-9`, although their child result records say `failure=None`. The pool records `shutdown_errors=[]` because each child adapter records its own timeout without raising it to the pool. Read the leaf records; the pool field alone does not certify clean process exits. The six waits are parallel and must not be added into 36 seconds.

The timeout stack proves the graph was in final JSON encoding at that instant. It does not prove encoding consumed the earlier wall budget. `native_moveit/process_result.json` is written before that final writer; its modification time is only about 0.408 seconds before the timeout stack. R1634's actual historical R1583 writer median was 0.711 seconds, with compact output 0.625 seconds. The 12.17% improvement failed the frozen 20% screen and is not evidence of resolving the shutdown. R1628's separate right-jaw physical alignment failure remains unresolved.

## What can be reproduced without a full physical task

Exact replay of R1628 `graph.close()` is unavailable: its final in-memory graph object, callback/executor state, thread lifetimes and complete final summary argument were not captured. `pre_shutdown_snapshot.json` and `messages.jsonl` do not reconstruct those identities or ownership states. A fake graph populated with those records would only test a synthetic close sequence. The historical JSON component already tested the narrower serialization question and should not be rerun unchanged.

The smallest useful next isolated component is the original observation search pool's startup and shutdown, with no search request and no physics. Retain all six original workers, unchanged ready/stop/stopped wire messages and sequence checks, source1621, native backend initialization, current CPU allocation, import auditing, original per-child 6-second wait and cleanup. One fixed pool trial is enough to ask whether interpreter teardown alone reproduces the leaf timeout. A successful startup/stop is not a reproduction of the historical used-worker shutdown. If it does not reproduce, stop and report that limit; a later separately frozen trial may run the one recorded measured-search input before shutdown, preserving its original algorithm budget and reporting that it reexecutes search rather than physical motion.

Use a staging-only instrumentation derivative or launch wrapper, hash-bound separately from the unchanged originals. It may emit bounded timing markers without altering return values, exceptions, wire contents, lock acquisition order or wait limits. Do not replace failed exits with `os._exit`, ignore child return codes, remove import auditing or add sleeps to force a favorable result.

Required per-process markers use real `perf_counter_ns`, `thread_time_ns` and PID:

- Parent close entry; stop enqueue and writer drain end; stopped frame reception; process wait entry, return/exception; original kill/reap; reader join and parent record completion.
- Child stop receipt; child result begin/end; stopped frame send and writer drain begin/end; `child_main` return.
- Import auditor `_finish` entry/exit, with the existing final audit retained. The current audit file proves that writer was reached, not that all interpreter/native destructors completed.
- Outer owned process exit timestamp and return code. Optionally sample `/proc/<owned_pid>/stat`, `status`, `wchan` and bounded thread states while the original wait runs; only exact owned children, no unrelated processes.

No full task or remote service is needed. Collection/execution remains root-owned and kernel-isolated, one pool trial, no retries, with finite output and wall bounds frozen before execution. Parent/child measurements must share the same host monotonic clock. Measuring six processes' CPU independently avoids mistaking scheduling contention for six serial waits. Report each original timeout/error even if the pool wrapper returns normally.

For a later necessary full task, the same bounded markers can additionally bracket the graph's existing close stages and the parent send/child intake/reply boundary while leaving the 15-second rule unchanged. This would measure the exact live close workload; an offline synthetic fixture cannot substitute for that evidence. Instrumentation overhead must remain separately reported and the original physical predicates remain unchanged.

No tests, benchmarks, services or physical steps were executed to produce this audit. No canonical source or historical evidence was changed. Exact input/source references and timestamps are in `SHUTDOWN_AUDIT.json`.
