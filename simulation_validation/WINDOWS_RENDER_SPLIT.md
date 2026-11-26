# Windows GPU rendering / Ubuntu physics and original algorithms

User direction, 2026-11-10 America/Los_Angeles: move simulation rendering to
Windows RTX 4070; retain ROS computation on Ubuntu. This is independent
simulation work, not production deployment or real robot operation.

Ubuntu remains the sole owner of `mj_step`, actuator writes, checks, source
time, task decisions and qualified closure. The native Windows MuJoCo 3.2.3
worker loads only verified scene data, restores measured snapshots into its
render-only replica, calls `mj_forward` for geometry and renders RGB/depth.
It cannot advance physics or send controls. The existing resident viewer and
WSL CUDA predictor remain separate processes.

The original 653 × 489 images, 15 Hz capture grid, camera calibration, depth
conversion and every physical/motion gate remain. GPU frames must be bound to
the exact run/model/state digest/frame/source timestamp that requested them.
Do not restamp a late image, substitute an old image, expose private world
state to the algorithm, silently fall back to CPU, or invent a completion.

An authenticated, pinned-TLS data service uses port 8770, separate from 8766
display and 8769 CUDA. No remote shell, code execution, hardware command or
runtime package installation endpoint. A Windows operator/Codex must review
and install the inert source kit locally once; subsequent activations carry
data only and must match the locally reviewed executable hashes. Each
activation is finite and never implicitly retried.

Validation order:

1. Byte/identity/size/expiry/duplicate/backpressure/scene confinement tests.
2. Actual native Windows OpenGL renderer reports RTX 4070 and MuJoCo 3.2.3;
   zero physics steps and zero attempted steps.
3. Hash-bound historical physical snapshots, original ray/projection optical
   checks, original dimensions and depth conversion, measured rendering and
   round-trip timing. Historical rendering is not current physics acceptance.
4. Fresh CUDA registration and historical inference round trip, then one
   frozen complete unknown-object supplemental-view task through loaded
   bilateral closure. No lift/hold and no production SUCCESS claim.

The measured R559 bottleneck was software RGB-D rendering: 196 frames,
39.906000151 seconds of render work, original 15 Hz; several capture steps
stalled the physical owner about 250 ms. Pipe benchmarks passed, but the
complete task still failed the original two-second reference acquisition.
The GPU split is not yet a measured performance improvement or a task pass.

Reference: https://mujoco.readthedocs.io/en/3.2.3/programming/visualization.html
