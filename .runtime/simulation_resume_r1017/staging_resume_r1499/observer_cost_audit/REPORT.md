# Observer throughput and task cost audit (read-only)

The next caller-candidate trial should retain observer source1471, with candidate binding/freeze evidence accepted separately from the complete diagnostic dataset. Changing the observer now would mix two variables. No active code, physical task, algorithm or service was run by this audit.

## Evidence for overflow

- 8 measurement invocations, 118 attempted/enqueued-or-dropped event records: 70 durable, 48 dropped. Calls1 and5 each retained12 events; the queue has only8 event slots. Calls2/3 and6/7 immediately followed them; calls4/8 retained none. This is an event queue, not an8-frame queue.
- Maximum pending15.30MiB of64MiB,70 of2048 records,20.36MiB durable of512MiB. Retained errors are bounded enqueue overflow (first32 errors only). Counters and event bursts strongly support slot pressure; the code uses one generic message for all admission causes and stores no per-drop reason/occupancy, so an exact per-drop cause split is unavailable.
- First complete measurement took1.319s; the next began1.80ms after it returned. The second complete measurement took1.849s; its successor began1.35ms later. These are original measurement invocation wall spans, not observer-only cost.
- Writer deduplication already exists:877 array references,240 unique arrays,637 cache hits. Referenced NPY bytes total67.69MB versus20.50MB unique. Each reference still serializes toNPY and hashes; each cache hit checks the stored file SHA again. A full preserved frame contains about11.24MB of repeated array references. Actual per-stage writer times are not instrumented, so hashing/readback/scheduling cost cannot be partitioned.

## Do not confuse worker time with caller blocking

- Enqueue snapshot/JSON/lock timing totals0.136719s wall and0.078459s caller threadCPU; asynchronous writer active-loop wall totals9.963535s. Writer wall includes descheduling and overlaps original processing. It is not9.96s of measured caller blocking and must not be added to the main task wall.
- The enqueue timer excludes some wrapper work (message serialization, dictionary construction, callable source hashing, deepcopy before enqueue). It therefore is not a complete observer-overhead measurement.
- Observer close wait was0.000356s; writer ended,0 unsealed records and0 pending bytes. Loss happened during capture, not close.

## Main task efficiency evidence

-109365 steps:218.730s simulation in1054.791s main-task wall,RTF0.20737. Pure mj_step cost14.218s, about1.35% of main-task wall; controller/exchange interval459.518s, graph.update303.434s, observation47.057s, publication44.599s, serialization21.659s. The controller interval includes next_command/commit IPC and checks: it is not pure controller computation. The graph.update interval is another main-thread block.
-3281 remote RGB-D frames,371.709s accumulated request roundtrip, Windows renderer43.848s and encoder138.505s. These nested/asynchronous counters overlap one another and the main-loop costs; do not sum them as independent overhead. Physical owner waited110.030s on the RGB-D pipeline. Maximum warm request0.29955s; no warm request exceeded original2s.
- Post-step sealing lasted24.954s until physics_finished, including about16.520s of remote-spool durable flush; it is distinct from motion. Observer close did not dominate it.
- Sampled whole-run threadCPU / runnable-queue sums: graph824.38/1357.68s, perception718.25/930.76s; physical369.05/2.69s, sensor574.80/5.92s. Sums across concurrent threads are not additive wall delays, but graph/perception scheduling contention is substantially greater than physical/sensor contention under the current split. Whole-run samples span1151.78s, including startup/shutdown.

## Minimal bounded next observer experiment

First record admission cause counters and queue high-water, without per-drop file I/O. For actual throughput repair, either (a) a separately tested8-to32-slot increase under unchanged64MiB/512MiB limits, or (b) one bounded queue item per actual measurement/request callback, preserving immediate copies at each original hook and all subevents, and accounting live batches plus queued bytes against the same global limits. Batching addresses multi-event bursts without blocking original calls; do not group different invocations merely because timestamps repeat. Test bursts, mutation after copy, nesting, shutdown, overflow and missing-evidence rejection. Keep failures explicit and no retry.

Neither this observer improvement nor the prior local codec benchmark proves whole-task speedup. The controller/graph handoff and CPU split deserve the separate next performance control, after caller correctness is measured; physics itself is already much faster than real time.
