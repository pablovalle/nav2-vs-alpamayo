# Data Dictionary and Provenance

This directory contains the **exact 540 closed-loop simulation runs** used for the
published tables in *Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from
Testing a Vision-Language-Action Model for Indoor Navigation*.

- **Analysis-ready dataset:** `data/paper_540/` — 9 CSV files, **540 rows total**, 49 columns each.
- **Exact upstream source splits and metadata:** `data/source/` — original `runs.csv`,
  `manifest.json`, `protocol.json`, `requested_configurations.json`,
  `requested_simulators.json`, `fidelity.json`, and dataset `README.md` files.
- **Checksums / row counts:** `data/CURATION_MANIFEST.json`.
- **Automated verification:** `python3 scripts/verify_paper_tables.py` (stdlib only, exit 0).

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

## 3. Scenario and Camera Definitions

| Scenarios (Table 1) | Description |
|---|---|
| `S0` | Clean — nominal surveyed building, no added movable obstacles |
| `S1` | Rotated seating — bench/sofa or armchair angled 35–48° into route boundary |
| `S2` | Chicane — two staggered furniture obstacles forcing an S-curve |
| `S3` | Low/slim profile — low coffee table (42.6 cm) or slim queue post |
| `S4` | Partial blockage — two obstacles partially blocking centerline |

| Camera preset (Table 2) | Height | Pitch | HFOV | Resolution |
|---|---:|---:|---:|---|
| `normal` | 1.18 m | −10.0° | 87.2° | 320×240 (4:3) |
| `tilted_up` | 1.18 m | 0.0° | 90.0° | 640×360 (16:9) |
| `alpamayo_g1_d455` | 1.32 m | −24.5° | 90.0° | 640×360 (16:9) |
| `alpamayo_benchmark` | 0.88 m | 0.0° | 120.0° | 512×512 (1:1) |

Environments: `g1_mainfloor` (University Main Floor, 28 routes) and `hall_mu` (University
Hall, 42 routes). The 30 test cases per robot/simulator are 6 stratified routes (3 per
environment: short, medium, long; 6.9–48.4 m nominal) × 5 scenarios. Episode limit is
300 s simulated time; primary arrival radius is 0.60 m.

## 4. Column Dictionary (49 Columns)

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
| `trajectory_path` | string | Relative path of the 10 Hz trajectory CSV recorded during the campaign (trajectories are not part of this release). |
| `video_path` | string | Relative path of the recorded MP4 (videos are not part of this release). |
| `log_path` | string | Relative path of the run log (logs are not part of this release). |
| `video_error` | string | Video reconstruction error message if recording/replay failed; empty otherwise. |
| `ros_domain_id` | int | ROS 2 DDS domain ID used by the worker during the campaign. |

## 5. Metric Definitions Used by `verify_paper_tables.py`

- **PASS % (`n`)**: count and percentage of `status == "PASS"`.
- **ARR % (`n`)**: count and percentage of `motion_outcome == "arrived"` (arrival regardless of contacts).
- **COLL % (`n`)**: count and percentage of runs with `contact_steps > 0`.
- **Falls (`n`, %)**: **reported from telemetry only** — falls are detected from robot base
  telemetry/trajectories, which are not part of the CSV release. Published values are printed
  for reference by the verifier and are not asserted.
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
  - `OSR(R)` (Oracle Success Rate — trajectory enters radius `R` at any time) requires
    per-trajectory minimum goal distance and therefore **cannot be recomputed from `runs.csv`**;
    the verifier prints the published OSR values for reference only.

## 6. Source Splits (`data/source/`)

| Directory | Contents | Role in paper dataset |
|---|---|---|
| `nav2_hf_1215/g1`, `nav2_hf_1215/go2` | 60 + 60 Nav2 rows + manifest/protocol/requested/fidelity JSON | Nav2 default-camera 120 runs |
| `campaign_v2/g1`, `campaign_v2/go2` | 180 + 180 consolidated rows (Nav2 + Alpamayo pure/shield) + metadata | Alpamayo pure/shield default 240 runs (Nav2 rows not used in paper tables) |
| `campaign_v2/camera_ablation/tilted_up` | 120 rows (pure + shield) + metadata | Pure G1 60 runs for Table 7 |
| `campaign_v2/camera_ablation/alpamayo_g1_d455` | 120 rows (pure + shield) + metadata | Pure G1 60 runs for Table 7 |
| `campaign_v2/camera_ablation/alpamayo_benchmark` | 120 rows (merged MuJoCo + IsaacSim) + metadata + `splits/` provenance | Pure G1 60 runs for Table 7 |
| `campaign_v2_retry22/g1` | 7 retried MuJoCo/G1 infrastructure failures + metadata | Replaces matching keys in default Alpamayo pure/shield |
| `campaign_v2_retry22/g1_cam_tilted_up` | 7 retried camera runs + metadata | Replaces matching keys in tilted-up split (adds 1 pure PASS) |
| `campaign_v2_retry22/g1_cam_alpamayo_g1_d455` | 5 retried camera runs + metadata | Replaces matching keys in D455 split |
| `campaign_v2_retry22/g1_cam_alpamayo_benchmark` | 3 retried camera runs + metadata | Replaces matching keys in benchmark split |

All source metadata JSON files (`manifest.json`, `protocol.json`,
`requested_configurations.json`, `requested_simulators.json`, `fidelity.json`) are preserved
verbatim. Per-file SHA-256 checksums and row counts are in `CURATION_MANIFEST.json`.

## 7. Known Non-Derivable Fields

The packaged `runs.csv` files do not contain 10 Hz trajectories, base-height telemetry, or
MP4 videos. Consequently:

- **Falls** (`Falls n (%)` columns in Tables 3–7) are published values from telemetry analysis
  and cannot be independently recomputed from the CSVs.
- **OSR(R)** in Table 8 requires minimum goal distance over the trajectory and is reported
  as a published reference column only.

Every other count, percentage, and summary statistic in Tables 3–8 is recomputed and
asserted by `scripts/verify_paper_tables.py` (333 assertions, exit code 0).
