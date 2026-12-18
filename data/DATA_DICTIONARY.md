# Data Dictionary and Provenance

This directory contains the **exact 540 closed-loop simulation runs** used for the
published tables in *Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from
Testing a Vision-Language-Action Model for Indoor Navigation*.

- **Analysis-ready dataset:** `data/paper_540/` — 9 CSV files, **540 rows total**, 49 columns each.
- **10 Hz trajectories:** `data/paper_540_trajectories/` — 10 `.tar.xz` archives with **540/540 trajectories** (schema `sim_time_s,x_m,y_m,yaw_rad`, **1,054,652 samples**), `MANIFEST_PAPER_540.csv`, and `canonical_goal_poses.json`.
- **Raw videos, logs & telemetry:** `data/ZENODO_ARCHIVE.md` — specification of the 20.99 GB 540-run Zenodo archive (527 finalized MP4s + 13 partial `.part.mp4`, 540 logs, 120 Nav2 fidelity telemetry bundles).
- **Exact upstream source splits and metadata:** `data/source/` — original `runs.csv`,
  `manifest.json`, `protocol.json`, `requested_configurations.json`,
  `requested_simulators.json`, `fidelity.json`, and dataset `README.md` files.
- **Checksums / row counts:** `data/CURATION_MANIFEST.json`.
- **Automated verification:** `python3 scripts/verify_paper_tables.py` (stdlib only, exit 0; **404 assertions**, including 540/540 trajectories, Falls 18/18, and OSR(R) 21/21).

## 1. Which CSVs Reproduce the Paper?

We verified every candidate result directory in the upstream archive against the paper's
published numbers. Only the following recipe reproduces all 540 runs and all Tables 3–8.

| Candidate | Default runs | Overall PASS | Verdict |
|---|---:|---|---|
| `pilot_stratified_360` | 360 | Nav2 81.7% (98/120), Alpamayo 13.3% (16/120), shield 15.8% (19/120) | **Does not match** the paper |
| `campaign_v2` Nav2 only | 120 | 83.3% (100/120); MuJoCo 90.0%, IsaacSim 90.0% | **Not the paper's Nav2 source** |
| `nav2_hf_1215` Nav2 | 120 | **76.7% (92/120)**; MuJoCo 73.3% (44/60), IsaacSim 80.0% (48/60) | **Matches Tables 3–5 and 8** |
| `campaign_v2` Alpamayo (raw) | 120 | 6.7% (8), COLL 83 | Partial: differs from paper COLL 85 and metrics |
| `campaign_v2` + `campaign_v2_retry22` | 120 | **6.7% (8), COLL 70.8% (85), Err 13.29/11.91, Stuck 20.3% (43.0 s), Contact 17.75 s** | **Matches Tables 3–6 and 8** |
| `campaign_v2` camera ablation (raw + retries) | 180 | Tilted up **6.7% (4)**, D455 **8.3% (5)**, Benchmark **43.3% (26)** | **Matches Table 7** |

**Exact paper recipe (implemented in `data/paper_540/`):**

1. **Default camera, Nav2 (120 runs):** `source/nav2_hf_1215/{g1,go2}/runs.csv` verbatim.
2. **Default camera, Alpamayo pure + shield (240 runs):** `source/campaign_v2/{g1,go2}/runs.csv`
   with rows from `source/campaign_v2_retry22/g1/runs.csv` replacing any row with the same
   key `(simulator, robot, approach, environment, case_id, rep)`. All 7 retried keys exist in
   the base splits; no rows were added.
3. **Camera ablation, Alpamayo pure G1 (180 runs):** for each of `tilted_up`,
   `alpamayo_g1_d455`, `alpamayo_benchmark`, take `source/campaign_v2/camera_ablation/<preset>/runs.csv`,
   apply the matching `campaign_v2_retry22` replacement by the same key, then filter to
   `approach == alpamayo_pure` and `robot == g1` (60 rows per preset).
   - The **Normal** camera baseline in Table 7 is the G1 subset of
     `paper_540/default_camera/alpamayo_pure_g1.csv` (already included in the 360 default runs).
   - `source/campaign_v2/camera_ablation/*/runs.csv` contain 120 runs each (pure + shield);
     only the 60 pure G1 runs per preset are part of the paper's +180 camera-ablation budget.

## 2. Analysis-Ready Splits (`data/paper_540/`)

| File | Rows | Scope | PASS | Table(s) |
|---|---:|---|---:|---|
| `default_camera/nav2_g1.csv` | 60 | Nav2, Unitree G1, normal camera, 2 sims × 30 cases | 42 | 3, 4, 5, 8 |
| `default_camera/nav2_go2.csv` | 60 | Nav2, Unitree Go2, normal camera, 2 sims × 30 cases | 50 | 3, 4, 5, 8 |
| `default_camera/alpamayo_pure_g1.csv` | 60 | Alpamayo, G1, normal camera | 5 | 3, 4, 5, 7 (Normal), 8 |
| `default_camera/alpamayo_pure_go2.csv` | 60 | Alpamayo, Go2, normal camera | 3 | 3, 4, 5, 8 |
| `default_camera/alpamayo_shield_g1.csv` | 60 | Alpamayo + shield, G1, normal camera | 2 | 6, 8 |
| `default_camera/alpamayo_shield_go2.csv` | 60 | Alpamayo + shield, Go2, normal camera | 3 | 6, 8 |
| `camera_ablation/tilted_up_g1.csv` | 60 | Alpamayo pure, G1, preset `tilted_up` | 4 | 7 |
| `camera_ablation/alpamayo_g1_d455_g1.csv` | 60 | Alpamayo pure, G1, preset `alpamayo_g1_d455` | 5 | 7 |
| `camera_ablation/alpamayo_benchmark_g1.csv` | 60 | Alpamayo pure, G1, preset `alpamayo_benchmark` | 26 | 7 |
| **Total** | **540** | 360 default-camera + 180 camera-ablation | **146** | 3–8 |

## 3. Bundled 10 Hz Trajectories & Manifest (`data/paper_540_trajectories/`)

| File / archive | Contents |
|---|---|
| `trajectories_receptionist_*.tar.xz` (5 archives) | 270 Go2 / MuJoCo-side paper trajectories grouped by paper split (30–60 CSVs each) |
| `trajectories_receptionist_g1_*.tar.xz` (5 archives) | 270 G1 / IsaacSim-side paper trajectories grouped by paper split (30–60 CSVs each) |
| `MANIFEST_PAPER_540.csv` | 540 rows mapping every curated paper run to its trajectory archive/member, SHA-256, video archive/status, and log path |
| `canonical_goal_poses.json` | Exact canonical goal `(x, y)` poses from the executed map YAMLs (`g1_mainfloor.yaml`, `hall_mu_places.yaml`) used for OSR(R) |

- **Coverage & schema:** **540 / 540 runs**; every CSV has the identical 4-column header `sim_time_s,x_m,y_m,yaw_rad` (10 Hz); **1,054,652 data rows** total; 10 deterministic `.tar.xz` archives totaling **22.67 MB** (largest archive 3.67 MB, all < 5 MB). `verify_paper_tables.py` reads all 10 archives in memory via `tarfile` (no temp extraction) and checks every manifest trajectory SHA-256 against its payload.
- **Manifest columns:** `split, run_id, robot, simulator, approach, camera_preset, scenario, status, video_status, video_archive, video_path, video_sha256, trajectory_archive, trajectory_path, trajectory_sha256, log_path`. `run_id = <split>/<simulator>/<environment>/<case_id>_rep<NN>` (540 unique); `video_status` is `finalized_mp4` (527) or `partial_unfinalized` (13).
- **OSR(R) formula:** for each run, `goal_name = case_id.split("-to-", 1)[1]`; `d_min = min_t hypot(x_t - gx, y_t - gy)` over all 10 Hz samples; `OSR(R) = 100 * count(d_min <= R) / 120` per default-camera approach (all runs in denominator, no exclusions). All **21 / 21** published percentages at `R = 0.6, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0 m` match exactly.
- **Falls recomputation:** `Falls(run) = 1` iff `status == "ERROR"` in the 540 curated rows. This is a 1:1 exact proxy for the **18 / 18 log-confirmed fall events** (simulator abort markers `lost its stance at` / `the simulated (G1|Go2) fell` in the raw logs; all 18 fall rows are `ERROR` and no other `ERROR` rows exist). All published table and paired-shield fall counts match exactly.

## 4. Scenario and Camera Definitions

| Scenarios (Table 1) | Description |
|---|---|
| `S0` | Clean — nominal surveyed building, no added movable obstacles |
| `S1` | Rotated seating — bench/sofa or armchair angled 35–48° into route boundary |
| `S2` | Chicane — two staggered furniture obstacles forcing an S-curve |
| `S3` | Low/slim profile — low coffee table (42.6 cm) or slim queue post |
| `S4` | Partial blockage — two obstacles partially blocking centerline |

| Camera preset (Table 2 as printed / executed legacy code) | Height | Pitch | HFOV (paper / executed) | Resolution (executed) |
|---|---:|---:|---|---|
| `normal` (G1) | 1.18 m | −10.0° | 87.2° / IsaacSim 87.2°, MuJoCo 57.8° | 320×240 (4:3) |
| Go2 default camera | ≈0.38 m | 0.0° | 57.8° / MuJoCo 57.8°, IsaacSim 87.2° | 320×240 (4:3) |
| `tilted_up` | 1.18 m | 0.0° | 90.0° / 90.0° (both sims) | 640×360 (16:9) |
| `alpamayo_g1_d455` | 1.32 m | −24.5° | 90.0° / 90.0° (both sims) | 640×360 (16:9) |
| `alpamayo_benchmark` | 0.88 m | 0.0° | 120.0° / 120.0° (both sims) | **512×512 (1:1)** |

**Executed-camera caveat:** All 540 archived runs used the executed values above. The paper PDF / Table 2 prints `alpamayo_benchmark` as `720×720` and a uniform 87.2° (G1) / 57.8° (Go2) HFOV; those are the post-run patched values. A patch applied on **2026-12-16** (after all camera-dependent runs) changed Benchmark 512→720, MuJoCo `normal` HFOV `None`→87.2, MuJoCo Go2 to explicit 57.8 (unchanged math from the default 45° vertical FOV), and IsaacSim Go2 87.2→57.8. During the archived runs, MuJoCo G1 `normal` and Go2 used MuJoCo's default 45° vertical FOV = **57.8° HFOV** at 320×240, while IsaacSim used **87.2°** for both G1 `normal` and Go2; `tilted_up` and `alpamayo_g1_d455` were 640×360 / 90° in both simulators. Do not import the post-run camera patch if reproducing the archived tables.

Environments: `g1_mainfloor` (University Main Floor, 28 routes) and `hall_mu` (University
Hall, 42 routes). The 30 test cases per robot/simulator are 6 stratified routes (3 per
environment: short, medium, long; 6.9–48.4 m nominal) × 5 scenarios. Episode limit is
300 s simulated time; primary arrival radius is 0.60 m.

## 5. Column Dictionary (49 Columns)

Every `runs.csv` in `paper_540/` and `source/` uses the same 49-column header.

| Column | Type | Description |
|---|---|---|
| `stage` | string | Experiment stage label (`pilot` in all packaged campaign splits). |
| `simulator` | string | Physics/rendering engine: `mujoco` or `isaacsim`. |
| `robot` | string | Embodiment: `g1` (Unitree G1 humanoid) or `go2` (Unitree Go2 quadruped). |
| `approach` | string | Controller configuration: `nav2`, `alpamayo_pure` (no LiDAR shield), or `alpamayo_shield` (Alpamayo through Nav2 `collision_monitor`). |
| `environment` | string | Scene: `g1_mainfloor` or `hall_mu`. |
| `scenario_id` | string | Obstacle scenario: `S0`, `S1`, `S2`, `S3`, or `S4`. |
| `case_id` | string | Unique case identifier, e.g. `g1-S3-vending_machines-to-storage_room` (route + scenario). |
| `rep` | int | Repetition index (all packaged paper runs use `rep=1`). |
| `status` | string | Final oracle verdict: `PASS` (stationary within 0.60 m, zero contact, no fall, before 300 s), `FAIL`, or `ERROR` (infrastructure failure). |
| `motion_outcome` | string | Navigation outcome flag: `arrived`, `arrival_deadline` (timeout), `aborted` (escort/action aborted), or empty (e.g. ERROR / missing odometry). |
| `arrival_sim_s` | float | Simulated time at which the runner declared arrival/stop (s). Empty if never declared arrival. |
| `end_to_end_wall_s` | float | Wall-clock duration of the execution (s), including simulator setup/teardown. |
| `xy_error_m` | float | Final planar Euclidean distance from final robot pose to goal (m). Primary arrival metric. |
| `final_x_m` | float | Final robot x coordinate in map frame (m). |
| `final_y_m` | float | Final robot y coordinate in map frame (m). |
| `final_yaw_deg` | float | Final robot heading in map frame (deg). |
| `estimated_route_m` | float | A* estimated route length from suite manifest (m), used as SPL reference length and pace denominator. |
| `path_length_m` | float | Executed planar path length from 10 Hz odometry (m). |
| `spl` | float | Success-weighted Path Length: `S_i * l_i / max(l_i, p_i)` with `S_i = 1` iff `status == PASS`, else `0`. |
| `progress_ratio` | float | Direct goal-distance progress in `[0,1]`: `clip(1 - final_direct_distance / initial_direct_distance, 0, 1)`. |
| `mean_speed_mps` | float | Mean planar speed over the run (m/s). |
| `contact_steps` | int | Count of simulation physics ticks with at least one environment/object contact (zero-contact oracle limit is 0). Paper contact duration (s) = mean(`contact_steps`) / 100. |
| `contact_violation` | bool | `True` iff physics contacts exceeded the allowed limit (`max_contact_steps=0`). |
| `first_contact_sim_s` | float | Simulated time of first physical contact (s); empty if no contact. |
| `first_contact_entity` | string | Identifier of the first contacted entity; empty if none. |
| `first_contact_type` | string | Contact classification (`environment`, `object`, …); empty if none. |
| `contacts_by_entity` | JSON string | Per-entity list of contact records (type/id/first time/contact steps); empty list `[]` if none. |
| `keepout_samples` | int | Samples inside restricted/keep-out zones (majority Nav2 map-specific check); empty string where not applicable (Alpamayo). |
| `min_clearance_m` | float | Minimum LiDAR/safety clearance observed (m); empty if unavailable. |
| `min_clearance_sim_s` | float | Simulated time of minimum clearance (s). |
| `min_object_dist_m` | float | Minimum exact XY distance from robot footprint to furniture OBBs (m); empty if not evaluated in that run. Negative means footprint overlap. |
| `closest_object_id` | string | Identifier of the closest furniture object. |
| `min_object_dist_sim_s` | float | Simulated time of minimum object distance (s). |
| `near_miss_steps` | int | Count of 10 Hz samples classified as near misses. |
| `rms_linear_acc_mps2` | float | Root-mean-square planar linear acceleration (m/s²). |
| `rms_planar_jerk_mps3` | float | RMS planar jerk from Savitzky–Golay-smoothed 10 Hz trajectory (m/s³). Paper Jerk = mean over executions. |
| `p95_planar_jerk_mps3` | float | 95th percentile planar jerk (m/s³). |
| `max_planar_jerk_mps3` | float | Maximum planar jerk (m/s³). |
| `rms_angular_vel_rps` | float | RMS angular velocity (rad/s). |
| `rms_angular_acc_rps2` | float | RMS angular acceleration (rad/s²). |
| `heading_oscillation_rad` | float | Total absolute heading change from 10 Hz trajectory (rad). Paper Osc (rad/m) = mean(`heading_oscillation_rad` / `path_length_m`). |
| `stuck_time_s` | float | Time spent nearly stationary (<0.05 m/s) (s). |
| `stuck_ratio` | float | Percentage of episode time nearly stationary (<0.05 m/s), 0–100. Paper Stuck % = mean(`stuck_ratio`). |
| `reason` | string | Human-readable failure cause(s), separated by ` \| `; empty for clean PASS runs. |
| `trajectory_path` | string | Relative path of the 10 Hz trajectory CSV recorded during the campaign. Trajectories are bundled in `data/paper_540_trajectories/` with normalized paper-split member paths (see `MANIFEST_PAPER_540.csv`). |
| `video_path` | string | Relative path of the recorded MP4 (raw videos are archived in the 540-run Zenodo record; see `data/ZENODO_ARCHIVE.md`). |
| `log_path` | string | Relative path of the run log (raw logs are archived in the 540-run Zenodo record). |
| `video_error` | string | Video reconstruction error message if recording/replay failed; empty otherwise. |
| `ros_domain_id` | int | ROS 2 DDS domain ID used by the worker during the campaign. |

## 6. Metric Definitions Used by `verify_paper_tables.py`

- **PASS % (`n`)**: count and percentage of `status == "PASS"`.
- **ARR % (`n`)**: count and percentage of `motion_outcome == "arrived"` (arrival regardless of contacts).
- **COLL % (`n`)**: count and percentage of runs with `contact_steps > 0`.
- **Falls (`n`, %)**: count of `status == "ERROR"` rows. On the 540 curated rows this is a 1:1
  exact proxy for the **18 log-confirmed fall events** (simulator abort markers in the raw logs);
  recomputed and asserted across Tables 3–7 (falls_n and falls_pct) and the paired shield
  breakdown (2 both / 3 pure-only / 7 shield-only; 18 fall rows total).
- **SPL Mean**: mean of the `spl` column.
- **Err mean / median (m)**: mean and median of `xy_error_m` over all runs.
- **Time / Pace (s / s·m⁻¹)**: mean `arrival_sim_s` and mean `arrival_sim_s / estimated_route_m`
  over runs with `motion_outcome == "arrived"` (ARR set).
- **Jerk (m/s³)**: mean of `rms_planar_jerk_mps3` over non-empty values.
- **Osc (rad/m)**: mean over non-empty runs of `heading_oscillation_rad / path_length_m`.
- **Stuck % (s)**: mean `stuck_ratio` (percentage) and mean `stuck_time_s` (seconds).
- **Contact (s)**: mean `contact_steps / 100` over all runs (physics tick counter at 100 Hz).
- **RQ4 arrival-oracle sweep (Table 8)**:
  - `ARR(R)` = percentage of runs with `motion_outcome != "aborted"` and `xy_error_m <= R`.
  - `PASS(R)` = percentage of those runs with `contact_steps == 0` and `keepout_samples == 0`
    (i.e. final within `R`, collision-free, no keep-out violation).
  - `OSR(R)` (Oracle Success Rate — trajectory enters radius `R` at any time) is recomputed
    from the 540 bundled 10 Hz trajectories + `canonical_goal_poses.json` as
    `100 * count(d_min <= R) / 120`; all **21 / 21** published values at `R = 0.6–5.0 m` are
    recomputed and asserted directly by `verify_paper_tables.py`.

## 7. Source Splits (`data/source/`)

| Directory | Contents | Role in paper dataset |
|---|---|---|
| `nav2_hf_1215/g1`, `nav2_hf_1215/go2` | 60 + 60 Nav2 rows + manifest/protocol/requested/fidelity JSON (`fidelity.json`: `"fidelity": "high"`) | Nav2 default-camera 120 runs (high-fidelity sensor-based Nav2) |
| `campaign_v2/g1`, `campaign_v2/go2` | 180 + 180 consolidated rows (Nav2 + Alpamayo pure/shield) + metadata | Alpamayo pure/shield default 240 runs (Nav2 rows not used in paper tables) |
| `campaign_v2/camera_ablation/tilted_up` | 120 rows (pure + shield) + metadata | Pure G1 60 runs for Table 7 |
| `campaign_v2/camera_ablation/alpamayo_g1_d455` | 120 rows (pure + shield) + metadata | Pure G1 60 runs for Table 7 |
| `campaign_v2/camera_ablation/alpamayo_benchmark` | 120 rows (merged MuJoCo + IsaacSim) + metadata + `splits/` provenance | Pure G1 60 runs for Table 7 |
| `campaign_v2_retry22/g1` | 7 retried MuJoCo/G1 infrastructure failures + metadata | Replaces matching keys in default Alpamayo pure/shield |
| `campaign_v2_retry22/g1_cam_tilted_up` | 7 retried camera runs + metadata | Replaces matching keys in tilted-up split (adds 1 pure PASS) |
| `campaign_v2_retry22/g1_cam_alpamayo_g1_d455` | 5 retried camera runs + metadata | Replaces matching keys in D455 split |
| `campaign_v2_retry22/g1_cam_alpamayo_benchmark` | 3 retried camera runs + metadata | Replaces matching keys in benchmark split |

The 120 Nav2 paper runs were executed with `--fidelity high` (sensor-based localization):
simulated Mid-360 LiDAR + base IMU with error/occlusion models → **RKO-LIO + SLAM Toolbox**
for G1, and simulated L1 LiDAR + base IMU → **Point-LIO + AMCL** for Go2, using the 3 prebuilt
SLAM maps bundled under `workspace/src/rcpt_bringup/maps/` (`university_localization/g1`,
`hall_mu_localization/g1`, `hall_mu_localization/go2`). Ground truth is restricted to evaluation.

All source metadata JSON files (`manifest.json`, `protocol.json`,
`requested_configurations.json`, `requested_simulators.json`, `fidelity.json`) are preserved
verbatim. Per-file SHA-256 checksums and row counts are in `CURATION_MANIFEST.json`.

## 8. Raw Archive Artifacts & Verification Scope

The CSV files in `data/paper_540/` plus the bundled 10 Hz trajectories in
`data/paper_540_trajectories/` are sufficient to recompute every published number in Tables 3–8:

- **Falls** are recomputable from `status == "ERROR"` (18/18 fall rows, confirmed 1:1 against
  the raw simulator logs; all 540 logs are archived in the Zenodo record).
- **OSR(R)** is recomputable from the 540 10 Hz trajectories and `canonical_goal_poses.json`
  (21/21 values).
- Raw MP4 videos (527 finalized + 13 unfinalized `.part.mp4` = 540/540) and 120 Nav2 fidelity
  telemetry bundles are not stored in git; they are specified in `data/ZENODO_ARCHIVE.md`
  (20.99 GB Zenodo record).

Every count, percentage, and summary statistic in Tables 3–8 — including Falls and OSR(R) —
is recomputed and asserted by `scripts/verify_paper_tables.py` (**404 assertions**, exit code 0).
