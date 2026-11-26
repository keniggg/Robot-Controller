# Windows fixed-camera RGB-D display

`windows_viewer.py` now defaults to `--rgbd-mode local --rgbd-hz 20`.
It verifies the existing scene hashes and restores each received state into a
separate display `MjData`. The model's `unknown_rgbd` camera supplies the fixed
wrist mounting and intrinsics. Only `mj_setState`, `mj_forward` and rendering
are used. No integration, object attachment, remote command or RGB-D return to
the Ubuntu algorithm is added.

RGB and metric depth are rendered locally; depth uses the same fixed 0.10–1.50 m
Turbo scale as Ubuntu. Invalid depth is black. The panel retains joint feedback,
task phase, observed supplemental-view decision and model calibration limits.
The new-image rate and render p50/p95 are distinct from the three-dimensional
viewer FPS and Ubuntu physics performance. The 20 Hz setting is a target;
Windows must report its actual renderer and measured rate. Repeated states do
not count as new renders. Finished/stale/paused states remain visibly labelled.

`--rgbd-mode source` explicitly selects the older Ubuntu diagnostic images.
This viewer update does not alter Ubuntu sensor cadence or the scene manifest.

The independently reviewed software bundle is served by optional read-only
GET `/viewer-upgrade.json` and `/viewer-upgrade.zip`. Existing `/health.json`,
`/manifest.json`, `/state.json` and `/viewer.zip` retain their meanings and
identity. The bridge must not execute code from scene packages. Windows Codex
must explicitly verify and install the separate four-file software upgrade,
preserve rollback copies and the WAITING_FOR_PHYSICS rule, and only then restart
the trusted local viewer/bridge. No production or WSL environment is involved.

Finite checks in the existing Windows environment:

```text
python.exe windows_viewer.py --scene <verified-scene> --check-only
python.exe windows_viewer.py --scene <verified-scene> --render-check-only
```

These checks render recorded states and do not establish live physics or a
successful grasp. The actual Windows GPU is confirmed only from
`local_rgbd.actual_renderer` in `viewer_diagnostics.json` during a viewer session
or `actual_renderer` printed by the finite rendering check.
