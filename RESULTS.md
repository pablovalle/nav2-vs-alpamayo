# Detailed Results (Tables 3–8)

Paper: [arXiv:2612.31680](https://arxiv.org/abs/2612.31680) · DOI: [10.48550/arXiv.2612.31680](https://doi.org/10.48550/arXiv.2612.31680).

All values below are recomputed and asserted directly from raw data in `data/paper_540/` and
`data/paper_540_trajectories/` by `python3 scripts/verify_paper_tables.py` (404 assertions, exit code `0`),
including **Falls** (18/18 fall rows, `status == "ERROR"` 1:1 with log-confirmed fall events) and
**OSR(R)** (21/21 values from the 540 bundled 10 Hz trajectories and canonical map goal poses);
see [`data/DATA_DICTIONARY.md`](data/DATA_DICTIONARY.md).

## Table 3 — Overall Navigation Performance (120 default-camera cases per approach)

| Approach | Runs | PASS % (n) | ARR % (n) | COLL % (n) | Falls n (%) | SPL Mean | Err (m) Mean/med. | Time / Pace (s / s·m⁻¹) | Jerk (m/s³) | Osc. (rad/m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Nav2** | 120 | **76.7 (92)** | 82.5 (99) | 5.8 (7) | 0 (0.0) | 0.76 | 3.79 / 0.18 | 82.2 / 3.66 | 2.05 | 0.77 |
| **Alpamayo** | 120 | 6.7 (8) | 12.5 (15) | 70.8 (85) | 5 (4.2) | 0.08 | 13.29 / 11.91 | 156.0 / 7.22 | 3.36 | 1.67 |

- Paired verdicts differ in 86/120 cases: 85 favor Nav2, 1 favors Alpamayo; 7 of Alpamayo's 8 passes are also Nav2 passes.
- On the 12 matched cases where both arrived, Nav2 averages 81.1 s (3.78 s·m⁻¹) versus 157.1 s (7.66 s·m⁻¹) for Alpamayo (Nav2 faster in 10/12).
- Clean `S0` baseline: Nav2 has 0 collisions (23/24 clean); Alpamayo collides in 17/24 (70.8%) with 1 pass.
- Nav2 ends closer to the goal in 106/120 runs (median 0.18 vs. 11.91 m) and is smoother (lower jerk 117/120, lower heading oscillation 114/120).
- The strict oracle excludes 7 arrivals for each approach—7.1% of Nav2 arrivals vs. 46.7% of Alpamayo arrivals; 78 of 85 Alpamayo collisions also failed to arrive.

## Table 4 — By Robotic Embodiment (60 cases per robot, RQ1.2)

| Approach | Robot | PASS % (n) | ARR % (n) | COLL % (n) | Falls n (%) | SPL Mean | Err (m) Mean/med. | Time / Pace (s / s·m⁻¹) | Jerk (m/s³) | Osc. (rad/m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Nav2 | G1 | **70.0 (42)** | 78.3 (47) | 6.7 (4) | 0 (0.0) | 0.69 | 4.23 / 0.19 | 93.2 / 3.99 | 3.30 | 1.04 |
| Alpamayo | G1 | 8.3 (5) | 18.3 (11) | 83.3 (50) | 3 (5.0) | 0.12 | 12.64 / 9.30 | 193.3 / 7.11 | 3.69 | 1.81 |
| Nav2 | Go2 | **83.3 (50)** | 86.7 (52) | 5.0 (3) | 0 (0.0) | 0.83 | 3.34 / 0.16 | 72.2 / 3.37 | 0.80 | 0.50 |
| Alpamayo | Go2 | 5.0 (3) | 6.7 (4) | 58.3 (35) | 2 (3.3) | 0.05 | 13.95 / 13.80 | 53.4 / 7.54 | 3.03 | 1.53 |

- Nav2's lead grows from 61.7 percentage points on G1 to 78.3 points on Go2.
- Alpamayo's low Go2 raw time (53.4 s) is misleading: all 4 Go2 arrivals occur on the shortest route (mean nominal 7.1 m vs. Nav2's 23.3 m across 52 arrivals); pace is 7.54 vs. 3.37 s·m⁻¹.
- Go2 has fewer Alpamayo collisions than G1 (35 vs. 50) but fewer arrivals (4 vs. 11) and larger median error (13.80 vs. 9.30 m).

## Table 5 — By Simulator (60 cases per simulator, RQ1.3)

| Approach | Simulator | PASS % (n) | ARR % (n) | COLL % (n) | Falls n (%) | SPL Mean | Err (m) Mean/med. | Time / Pace (s / s·m⁻¹) | Jerk (m/s³) | Osc. (rad/m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Nav2 | MuJoCo | **73.3 (44)** | 80.0 (48) | 6.7 (4) | 0 (0.0) | 0.73 | 4.27 / 0.16 | 84.6 / 3.89 | 1.92 | 0.75 |
| Alpamayo | MuJoCo | 6.7 (4) | 13.3 (8) | 66.7 (40) | 2 (3.3) | 0.09 | 12.93 / 12.07 | 148.1 / 8.47 | 3.23 | 1.70 |
| Nav2 | IsaacSim | **80.0 (48)** | 85.0 (51) | 5.0 (3) | 0 (0.0) | 0.79 | 3.30 / 0.19 | 79.8 / 3.45 | 2.18 | 0.80 |
| Alpamayo | IsaacSim | 6.7 (4) | 11.7 (7) | 75.0 (45) | 3 (5.0) | 0.08 | 13.65 / 11.35 | 165.0 / 5.80 | 3.49 | 1.64 |

Cross-simulator agreement:
- **Nav2:** 52/60 cases agree on pass/fail (42 pass in both; 1 collision-verdict disagreement).
- **Alpamayo:** identical aggregate 6.7% PASS hides low case-level agreement—only 1 of 7 unique passing cases passes in both simulators (3 MuJoCo-only, 3 IsaacSim-only), and collision verdicts disagree in 19/60 cases.
- Photorealism did not improve zero-shot performance: IsaacSim records more Alpamayo collisions (45 vs. 40) and is slightly slower (165.0 vs. 148.1 s mean arrival time).

## Table 6 — Reactive LiDAR Shield Effect (120 paired default-camera cases, RQ2)

| Approach | Runs | PASS % (n) | ARR % (n) | COLL % (n) | Falls n (%) | SPL Mean | Err (m) Mean/med. | Stuck % (s) | Contact (s) | Jerk (m/s³) | Osc. (rad/m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Alpamayo | 120 | 6.7 (8) | 12.5 (15) | 70.8 (85) | 5 (4.2) | 0.08 | 13.29 / 11.91 | 20.3 (43.0) | 17.75 | 3.36 | 1.67 |
| Alpamayo + shield | 120 | **4.2 (5)** | 7.5 (9) | **75.8 (91)** | **9 (7.5)** | 0.06 | 13.98 / 13.60 | 28.2 (63.7) | 24.10 | 3.28 | 1.46 |

- Paired collisions: 76 both, 9 only without shield, 15 only with shield; paired falls: 2 both, 3 only Alpamayo, 7 only shield.
- Among the 76 runs colliding in both configurations, 47 had longer contact and more low-speed motion with the shield.
- The shield repaired 2 previously colliding runs but broke 5 of the 8 original passes.
- On the 5 matched arrival cases, mean travel time increases from 99.7 s to 120.0 s; stuck time is measured at <0.05 m/s.

## Table 7 — G1 Camera Configuration Sensitivity (60 G1 cases per preset, RQ3)

| Camera | PASS % (n) | ARR % (n) | COLL % (n) | Falls n (%) | SPL Mean | Err (m) Mean/med. | Stuck % | Contact (s) | Jerk (m/s³) | Osc. (rad/m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Normal (default) | 8.3 (5) | 18.3 (11) | 83.3 (50) | 3 (5.0) | 0.12 | 12.64 / 9.30 | 4.6 | 11.47 | 3.69 | 1.81 |
| Tilted up | 6.7 (4) | 15.0 (9) | 71.7 (43) | 3 (5.0) | 0.10 | 14.38 / 10.02 | 4.8 | 16.60 | 3.69 | 1.76 |
| D455 (`alpamayo_g1_d455`) | 8.3 (5) | 11.7 (7) | 71.7 (43) | 0 (0.0) | 0.06 | 13.97 / 12.96 | 2.8 | 4.92 | 3.79 | 2.20 |
| Benchmark (`alpamayo_benchmark`) | **43.3 (26)** | **56.7 (34)** | **50.0 (30)** | 1 (1.7) | **0.41** | 8.48 / **0.54** | 3.7 | 7.05 | 3.46 | 1.20 |

- Normal and D455 passes are disjoint: 4/5 Normal passes are on `lounge → storage_room`; 4/5 D455 passes are on `toilets → rear_entry`.
- Benchmark preserves 4/5 baseline passes and solves 22 new cases (20 previously collided); passes rise 1 → 13 in MuJoCo and 4 → 13 in IsaacSim.
- Even the best preset (43.3%) remains far below the Nav2 G1 reference on the same 60 cases (70.0% PASS, 6.7% collisions; Table 4).
- Camera presets (as executed): Normal = 1.18 m / −10.0° pitch / 320×240 (HFOV 87.2° in IsaacSim, 57.8° in MuJoCo via default 45° vertical FOV); Tilted up = 1.18 m / 0.0° / 90.0° / 640×360; D455 = 1.32 m / −24.5° / 90.0° / 640×360; Benchmark = 0.88 m / 0.0° / 120.0° / **512×512**.
- Executed-camera caveat: all 540 archived runs used the executed values above. The paper PDF / Table 2 prints `720×720` for Benchmark and a uniform 87.2° (G1) / 57.8° (Go2) HFOV; those are the post-run patched values (a 2026-12-16 patch changed Benchmark 512→720, MuJoCo `normal` None→87.2, MuJoCo Go2 to explicit 57.8 (same math), and IsaacSim Go2 87.2→57.8). During the archived runs MuJoCo G1 `normal` and Go2 used the default 45° vertical FOV = 57.8° HFOV at 320×240, while IsaacSim used 87.2° for both G1 `normal` and Go2.

## Table 8 — Arrival-Oracle Sensitivity (360 default-camera executions, RQ4)

Rates (%) as the arrival radius `R` relaxes from 0.60 m to 5.0 m; `PASS(R)` requires final position within `R`, zero contact, and no keep-out violation. `OSR(R)` is recomputed directly from the 540 bundled 10 Hz trajectories (minimum Euclidean distance to canonical goal poses; all 21/21 values asserted by `verify_paper_tables.py`).

| R (m) | Nav2 PASS | Nav2 ARR | Nav2 OSR | Alpamayo PASS | Alpamayo ARR | Alpamayo OSR | Shield PASS | Shield ARR | Shield OSR |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.6 | 76.7 | 82.5 | 85.0 | 6.7 | 12.5 | 12.5 | 4.2 | 7.5 | 8.3 |
| 1.0 | 77.5 | 83.3 | 85.0 | 7.5 | 14.2 | 25.0 | 5.8 | 9.2 | 15.8 |
| 1.5 | 77.5 | 83.3 | 85.0 | 9.2 | 16.7 | 29.2 | 9.2 | 14.2 | 22.5 |
| 2.0 | 77.5 | 83.3 | 85.0 | 10.0 | 17.5 | 30.8 | 9.2 | 15.0 | 25.8 |
| 3.0 | 77.5 | 83.3 | 85.0 | 11.7 | 20.8 | 41.7 | 10.8 | 18.3 | 28.3 |
| 4.0 | 77.5 | 83.3 | 85.8 | 12.5 | 25.0 | 47.5 | 13.3 | 21.7 | 33.3 |
| 5.0 | 77.5 | 83.3 | 85.8 | 13.3 | 27.5 | 53.3 | 13.3 | 23.3 | 37.5 |

- Relaxing the radius leaves conclusions unchanged: Nav2 stays ~77.5% PASS while both Alpamayo variants reach only 13.3% PASS at 5.0 m (more than 60 percentage points behind at every radius).
- OSR overstates safety: Alpamayo's 53.3% OSR at 5.0 m is driven by trajectory entries, while 2 of its passing runs (and 3 of shield's) at 5.0 m are timeouts inside the region.
- Nav2's remaining ~14.2% failures never come close to the goal even at 5.0 m.
- Example (`toilets → rear_entry`, G1, IsaacSim, `S0`): Nav2 ends at 0.15 m (PASS); Alpamayo minimum 0.86 m, ends 9.10 m after contact at 18 s; shield ends 0.47 m after contact at 19 s. Under `S1`: Nav2 ends 0.19 m (PASS); Alpamayo minimum 0.87 m, ends 5.45 m after contact at 18 s; shield minimum 1.12 m, ends 2.22 m with no contact but timeout.

## Key Findings (RQ1–RQ4)

- **RQ1.1 Overall:** Nav2 achieves 11.45× higher collision-free completion (92 vs. 8), 12.21× fewer collisions (7 vs. 85), 0 vs. 5 falls, 9.50× higher SPL, smoother motion, and ~2× faster arrivals.
- **RQ1.2 Embodiment:** Zero-shot Alpamayo transfers poorly across robots (G1 8.3% vs. Go2 5.0% PASS); Nav2 reaches 70.0% on G1 and 83.3% on Go2.
- **RQ1.3 Simulator:** Identical 6.7% Alpamayo PASS in MuJoCo and IsaacSim conceals case-level disagreement (only 1 passing case shared; 19/60 collision disagreements vs. 1 for Nav2).
- **RQ2 Shield:** A stop-only LiDAR shield without replanning or policy feedback worsens collisions (70.8% → 75.8%), falls (5 → 9), stuck time (43.0 → 63.7 s), contact duration (17.75 → 24.10 s), and PASS (8 → 5).
- **RQ3 Camera:** Matching the G1 camera to Alpamayo's benchmark setup raises PASS from 8.3% to 43.3% (5 → 26) and drops median error from 9.30 m to 0.54 m, but still trails Nav2 (70.0%).
- **RQ4 Oracle:** Relaxing arrival tolerance from 0.6 m to 5.0 m does not change conclusions; relaxed oracles and OSR hide collisions, falls, and non-intentional stops.

## 540-Run Raw Simulation Videos & Telemetry Archive (Zenodo)

The companion Zenodo record (~**20.99 GB**, documented in [`data/ZENODO_ARCHIVE.md`](data/ZENODO_ARCHIVE.md)) preserves every raw artifact for the 540 curated paper runs:

- **Videos — 540 / 540 runs accounted for:** **527 finalized MP4s** (valid ISO-BMFF `ftyp`, 20.30 GB payload, archived byte-for-byte in uncompressed `.tar` parts) + **13 unfinalized `.part.mp4`** recordings (transparently included, not playable finalized videos; 527 + 13 = 540/540).
- **Logs & telemetry:** **540 / 540 raw simulator logs** (including all 18/18 fall events) and **120 / 120 Nav2 fidelity telemetry bundles** (780 per-run fidelity files for the 60 Go2 + 60 G1 curated Nav2 runs).
- **Trajectories & metadata:** 10 trajectory archives (identical to `data/paper_540_trajectories/`), 12 source pilot metadata directories, **`MANIFEST_PAPER_540.csv`** (per-run archive member + SHA-256 mapping), and **`SHA256SUMS.txt`**.

The Zenodo DOI/URL will be added here and to `zenodoUrl` in [`docs/site-config.js`](docs/site-config.js) once the record is published.
