# Simulation validation scope

This directory is an independent validation entry, explicitly requested by the user on 2026-11-04. Production robot operation and production repair are paused.

- Do not connect to any real robot, camera, ROS master, hardware driver, or external prediction service. Do not start, stop, or reconfigure production nodes.
- Do not edit production source, launch files, deployment configuration, safety gates, or historical evidence. Import the real production algorithms; replace transport and time only within a kernel-isolated replay process.
- No automatic deployment, GitHub write, cleanup, or record migration.
- Default commands are read-only. Explicit experiment outputs go to the verified SSD backend, with no fallback. Inputs stay read-only.
- Preserve source/header timestamps and recorded reception timestamps. Fault injection is a separate derived input, with its seed, exact edits and delivery schedule recorded.
- Distinguish Mock, recorded-input replay, real MuJoCo mj_step, complete robot model, and end-to-end task runs. A passing replay is not a grasp success or physical simulation success.
- Phase 1 requires at least ten distinct, evidenced historical failed attempts, deterministic repeatability, first-failure attribution and delay/support-missing injections. Missing inputs or unexecuted stages must remain explicit.
- Phase 2 and phase 3 are not accepted by phase 1 results; no transition to hardware is implied.

## 2026-11-04 unknown-object and deployment separation clarification

- The world builder may know a synthetic object's shape, dimensions, material and pose. The grasp algorithm must treat it as unknown. Transfer only RGB-D, camera calibration, virtual robot feedback and genuine simulation timestamps; never transfer ground-truth dimensions, object pose, semantic/object-ID masks, precomputed grasps or hidden surfaces.
- The 40 mm object-side limit is a scene sampling rule, not an algorithm prior or a replacement for the unchanged 50 mm gripper model and clearance checks.
- The current requested experiment uses opaque regular objects, infinite support, varied poses, reachable supplemental views, and stops before lift. `lift_tested=false` is not `lift_success=true`, and partial closure is not complete task success.
- All new adapters, simulation launchers and private rendering dependencies stay here. Do not put simulation transports, feedback, generated MJCF, packages or parameters into production src/deployment/launch/runtime configuration. Import production algorithms read-only; do not change their gates.
- This directory is explicitly excluded from hardware deployment. See `PRODUCTION_EXCLUSION.md`. A finished display state must remain labelled finished; a sensor/geometry component test must not be labelled a complete unknown-object grasp task.

## 2026-11-04 explicit A dynamic component experiment

The user subsequently authorized an independent dynamic derivative of the hash-bound A static scene, one real baseline, and only if numerically valid and controllable a same-configuration display batch limited to ten rounds / 120 seconds. This specific component experiment may evaluate closure/lift/hold when their controller and criteria are available; it does not authorize production deployment or relax the unknown-object sensor gate. Preserve all existing physical values; initialize/reset state only, never prescribe qpos during stepping. On a blocked or failed baseline, record evidence and stop without automatic tuning or retry. Windows uses its existing trusted viewer, consumes scene data only, and retains WAITING_FOR_PHYSICS.

## 2026-11-05 continuation of isolated validation

The user requested continued MuJoCo simulation and extensive validation before any hardware deployment. This authorizes further bounded, reviewed simulation corrections and experiments after the prior baseline stopped. Each comparison freezes its factors and criteria before running; retain every outcome. Current study: eight finite contrasts of source-backed A mimic/adjacent-body import semantics and Euler/implicitfast numerical integration. Physical mass, inertia, friction, gravity, timestep, CAD and hardware limits remain fixed. No autonomous unbounded parameter search, no deployment, no hardware access, and no subagents. A completed stability study is not full autonomous grasp acceptance.

## 2026-11-05 complete-task robustness clarification

- Robustness means high grasp success and complete-task completion rates across the entire unknown-object workflow. Stable holding, camera rendering, sampled-scene admission and pytest passes are component evidence only.
- Improve algorithms and handoffs through bounded simulation batches, first-failure analysis, targeted corrections, regression and withheld scenes. Keep each revision and every failure; do not automatically tune/retry indefinitely or promote to hardware.
- The camera is rigidly fixed to the wrist. User photographs confirm the physical installation relationship, but do not supply numeric calibration. The user has no further CAD/material documentation; use existing camera documentation and recordings rather than repeating that request.
- Objects must be fully inside the RGB-D image with an interior border reserve, not necessarily centered. Test different image regions and initial joint configurations. Record rejected initializations; do not silently replace them or feed private object truth to the algorithm.
- Report grasp success, complete-task completion, admission rejection, safe stop, timeout and unexecuted cases separately. Do not report a task success rate without complete-task trials. Preserve the original success predicates and all production gates.
- Algorithm revisions remain in the isolated validation scope; production source/deployment and hardware remain paused. Deployment requires a separate later user instruction.

## 2026-11-07 user stage boundary: postpone lift until electronic skin

- The user now excludes the post-grasp upward motion and subsequent hold from this phase. Continue observation, supplemental-view decision/motion, planning, approach and gripper closure verification. Stop physical advancement at the validated closure boundary.
- Do not continue lift/hold numerical experiments or work on tactile calibration in this task. Existing lift failures and diagnostic evidence remain unchanged for later work after the user adds electronic skin.
- Record `lift_tested=false`, `lift_success=null`/`not_evaluated`; a passing closure component is not a full autonomous grasp or full-task success. Do not revise original production gates to manufacture partial-task authority.

## 2026-11-06 user CUDA steering

- Prefer the real original CUDA PointNet2 implementation in the existing Windows WSL GPU environment. Do not integrate the experimental Ubuntu CPU forward port into the task.
- The WSL GPU predictor is a separate simulation-only process, independent of the native Windows display. Do not start/reuse the production 8000/8001 stack or change the existing environment. MuJoCo stepping, source time and task gates remain owned by Ubuntu.
- First qualify the actual CUDA extension and original pretrained network on a hash-bound historical virtual RGB-D frame. This is neither live task integration nor a grasp trial. Preserve failures and exact timestamps; never substitute CPU, mock responses, or current wall time.
- Separate read-only artifact delivery may supply a Windows Codex-reviewed diagnostic kit. It grants no command/control interface and must not alter port 8766, its scene, viewer or bridge rules.

## 2026-11-06 reported CUDA qualification and explicit simulation data link

- User reported one successful real original PointNet2/GraspNet CUDA inference in the existing WSL2 grasp6d118 environment. Preserve the report as user-supplied until its raw files are received; it is not live transport or a grasp trial.
- Implement a separate finite TLS/authenticated Windows sidecar and network-denied WSL inference worker. The original task process remains network-denied and exchanges typed RGB-D requests/candidate responses through an experiment-bound spool. No production endpoint, remote shell, robot control, or modification of the existing viewer service is authorized by this link.
- Keep original request bytes, IDs, timestamps, timeout and protocol/candidate validators. One worker loads the qualified original CUDA network once. No CPU fallback or implicit inference retry. Per session at most 32 predictions and 1800 seconds.

## 2026-11-07 explicit two-hour save-and-pause window

- User requests continued work with automatic save/pause two hours after the 09:31:18 UTC request receipt, then waiting for explicit wake-up. Deadline: 2026-11-07 11:31:18 UTC (03:31:18 America/Los_Angeles).
- The two previous CUDA links expired before any registration. For this explicit window, the authenticated Ubuntu data-service rendezvous may remain available until the hash-bound user pause deadline, up to 7200 seconds. This changes only waiting for Windows setup, not any prediction/task/physics timeout or safety gate.
- Start the single historical-frame communication check only after a fresh, correctly bound WSL worker registers. Do not rerun the accepted offline CUDA qualification. The Windows/WSL worker retains its 1800-second and 32-request bounds; the deadline saver stops only processes owned by this campaign.
- Preserve expiry/failure evidence and save current progress before latching pause. No automatic resume, new experiment, real hardware operation or GitHub write after the pause; the user must wake this task.

## 2026-11-08 explicit resume and fixed CUDA service entry

- User woke the task after the completed one-shot pause. Do not reuse that expired deadline or manufacture a new two-hour pause request.
- User asks to reuse a fixed inference start/stop entry like the display service, and requests Windows Codex installation instructions. Reuse a private pinned TLS service identity and locally reviewed Windows watcher. Each explicitly started finite data activation still has a fresh identity, <=1800 seconds and <=32 predictions; never reuse expired results or automatically retry a failed activation.
- The Windows watcher may remain idle and discover new activations. It may execute only byte-identical copies of already locally reviewed adapters; changed executable/runtime/model identities require a separately reviewed upgrade. It is not a remote command channel.
- Electronic-skin calibration is owned by another Codex session. Do not inspect, stop, reconfigure or consume its devices/processes. All prior no-hardware, no-production-edit, no-lift and SSD evidence rules remain.

## 2026-11-11 user separates physical-chain and real-time acceptance

- User explicitly chose: “先完成仿真时间下的补视至闭合链路，实时性能单独验收（推荐）”. For this independent phase, original application task deadlines may follow actual MuJoCo source time, with their original numeric limits. This supersedes requiring host real-time task completion before evaluating the physical chain.
- Bind Python task/perception clocks, captured default clock arguments and the isolated C++ reference-endpoint clock to one declared source-time mapping. Production files stay read-only; C++ clock substitution must be an exact, recorded clock-only derivative in the isolated build.
- Only real parent physical steps advance the source clock. Preserve message timestamps, all geometry/trajectory/contact/feedback checks and model values. A clock adaptation cannot fabricate arrival, observation, actuation or closure.
- Keep independent real-time transport and outer watchdogs, finite native/search/prediction resource bounds, and real wall/CPU evidence. Do not label original diagnostic durations from substituted clocks as real time. Passing this physical-chain phase does not pass real-time performance or hardware acceptance.
- Freeze bounded comparisons and retain every outcome. The phase still ends at independent bilateral loaded closure; lift and hardware remain excluded.

## 2026-11-12 controlled-variable debugging and explicit subagent permission

- User requires simulation to diagnose source errors, including unreasonable timeouts and coupled handoffs. Classify limits by their actual origin, clock domain and purpose; do not assume a limit is valid merely because it occurs in original source. First establish the physical supplemental-view-to-loaded-closure workflow; evaluate real-time performance separately.
- Keep each comparison finite with frozen scene, input, seed and acceptance criteria, and change one declared factor at a time. Isolated source derivatives may test a diagnosed logic correction with counterexamples and negative controls. Label the derivative explicitly; do not present it as unchanged production behavior or alter historical outcomes. Production source and deployment remain read-only.
- User explicitly resumed with “恢复继续,可以使用子代理了”. This supersedes the earlier no-subagents restriction for this task. Delegate independent analysis and verification where useful. Physical stepping, source time, command commits and actual experiment start/stop retain one owner; agents must not independently launch hardware or competing physics tasks.

## 2026-11-12 simulation speed priority and explicit higher-limit authorization

- User now requires runtime optimization and explicitly permits raising speed limits in the simulation to first validate logic, handoffs and supplemental-view completion. Do not spend substantial effort seeking optimal initial-to-view or view-to-pregrasp routes at this stage.
- Higher limits must be a separately identified simulation parameter derivative with a finite predeclared comparison. Production source/configuration and hardware remain unchanged. Record actual trajectory duration, physical tracking and wall-time improvement; a changed limit is not measured speedup.
- Keep actual MuJoCo stepping, ownership, feedback, geometry/collision, joint range and contact checks. Do not fabricate progress, drop required checks or label accelerated simulation as original-limit, real-time or hardware acceptance. Lift remains excluded.
- The first selected main-motion contrast changes strict velocity scaling 0.2 to 0.8 and Joint3/4/6 velocity caps 0.02 to 0.08 rad/s. Other arm caps, native limits, acceleration, observation profiles, gripper and physical model values stay unchanged. This is not a claim of fourfold speed for every phase. The exact authorization and checks are frozen in campaign simulation_speed_plan_r1164.

