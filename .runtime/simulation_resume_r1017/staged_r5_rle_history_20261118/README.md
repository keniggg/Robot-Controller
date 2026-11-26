# Staged R5 Z_RLE component comparison

Prepared only. The benchmark has not been imported, run, timed or tested. This
folder does not alter a task source manifest, Windows kit, service or installation.
Run it only after the active functional trial, with the existing isolated offline
runner, a fresh verified SSD output and a newly frozen helper/input binding.
The script defaults to describing the plan; `--run` never starts the runner itself.

The frozen input contains all 120 R1377 frames. Original RGB8 and float32 metric
depth are recovered from each retained lossless `response.json`, checked against
`consumed.json`, the original pixel digest and depth-reference/NPY digests. The
saved JPG is lossy display RGB, and the PNG is depth pseudocolor; neither is used.
No rendering, new exposure, physics, CUDA, ROS or network call occurs.

The exact R5 `digest`, `encode_pixels` and `decode_pixels` functions are extracted
from the SHA-bound retained ZIP. The comparison changes one AST call:

```python
# Original
zlib.compress(transformed, 1)

# Candidate helper, same transformed bytes and zlib stream format
compressor = zlib.compressobj(level=1, strategy=zlib.Z_RLE)
compressor.compress(transformed) + compressor.flush()
```

The left-delta/plane transform, float bits, RGB, SHA, base64, schema, dimensions,
intrinsics and timestamps stay the same. AST rollback must equal the original
functions. Both outputs pass the unchanged original decoder and exact pixel-byte
checks after every timed encode. Compressed bytes may differ across strategy and
zlib version; their SHA, byte count and full JSON payload size are recorded.

The fixed design is three repeats per frame, with paired AB/BA order determined
by `(frame_index + repetition) % 2`. There are at most 720 encode calls, 180 seconds
and 4 MiB of row output. No automatic retry or sample exclusion is allowed. Frame
0 is separate; the primary result is the p95 of 119 per-frame median-of-three wall
times. All 357 warm calls per strategy and process CPU times are also reported.
File loading, source verification and decoder checks are outside encode timers.

Before a later execution, the owner should verify current CPU/memory/I/O load,
choose a single available CPU/core allocation with the runner's numerical-library
thread limits set to one, bind the helper/input hashes and verify the actual SSD
mount. The isolated runner must retain a 180-second outer watchdog. The script
does not assess whether another physical owner is active; that remains the owner's
launch prerequisite.

Interpretation is limited to this Ubuntu CPU-only codec and this frozen input.
The 66.6667 ms target remains the existing complete RGB-D roundtrip goal, not an
encode-only pass threshold. A smaller local encode time is not Windows speedup,
15 Hz acceptance, optical requalification or full-task improvement. Larger encoded
payloads can erase a compression-time benefit on the actual transport. No encoded
payload copies are retained, and original evidence is not modified or deleted.

Files:

- `benchmark_r5_rle.py`: inert-unless-run component entry.
- `inputs.json`: frozen source paths/SHA256, all original frame identities, source
  timestamps and per-frame pixel digests.
