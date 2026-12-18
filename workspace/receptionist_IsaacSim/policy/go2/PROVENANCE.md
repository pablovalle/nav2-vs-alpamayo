The frozen Walk checkpoint is from
https://github.com/saifahmadgit/go2-sim2real-deploy,
commit `92b847b2f4e5b5974846d99f3ce2a494c242c121`,
`example/go2/low_level/final/walk.pt`.
SHA-256: `65367faebe875faddd8513e12fc3211b9185857e59b3e5cabbef454d46976dfc`.
Its BSD-3-Clause license is in `LICENSE`.

The CPU actor, observation ordering, variable-gain PD control and initial pose
are adapted from the Go2 Vision Testing Exercise Walk adapter. Its license is
in `LICENSE.adapter`. The actor has 49 observations and 16 actions: twelve
joint targets and four leg stiffness adjustments, in FR, FL, RR, RL order.
Physics runs at 500 Hz and inference at 50 Hz. Only PyTorch inference is
required; the original adapter's unused ONNX initialization is omitted.

The command bounds in `config/go2.yaml` are simulation operating limits,
not measured firmware limits. On MuJoCo 3.3.7 and PyTorch 2.7.1 CPU, independent
four-second commands after two seconds of settling produced:

| Command (vx, vy, wz) | Mean body response (vx, vy, wz) |
| --- | --- |
| (0, 0, 0) | (0.00009, 0.00007, 0.00033) |
| (0.15, 0, 0) | (0.109, -0.002, 0.009) |
| (0.20, 0, 0) | (0.202, 0.014, 0.026) |
| (0.30, 0, 0) | (0.301, 0.008, 0.023) |
| (0, 0.30, 0) | (-0.009, 0.141, -0.033) |
| (0, -0.30, 0) | (0.030, -0.148, 0.018) |
| (0, 0, 0.50) | (-0.011, -0.003, 0.292) |
| (0, 0, -0.50) | (-0.001, 0.022, -0.333) |

Commands of 0.05 and 0.10 m/s barely moved the model. The positive 0.30 rad/s
turn also barely moved it. These are simulation observations, not a hardware
calibration. The bridge never raises commands after Collision Monitor.

The initial source application capped forward commands at 0.3 m/s. The
provider's walking deployment example at the same pinned revision uses
`FORWARD_VX = 0.4`:
https://github.com/saifahmadgit/go2-sim2real-deploy/blob/92b847b2f4e5b5974846d99f3ce2a494c242c121/example/go2/low_level/final/go2_policy_walk.py
The updated forward limit was checked with this repository's exact checkpoint.
Six-second commands after two seconds of settling gave these mean planar
body velocities; all poses remained finite and upright:

| Command (vx, vy, wz) | Mean response (vx, vy, wz) |
| --- | --- |
| (0.40, 0, 0) | (0.383, 0.011, 0.028) |
| (0.40, 0, 0.30) | (0.375, 0.014, 0.248) |
| (0.40, 0, -0.30) | (0.396, 0.014, -0.215) |
| (0.40, 0, 0.50) | (0.378, 0.017, 0.390) |
| (0.40, 0, -0.50) | (0.401, 0.016, -0.388) |
