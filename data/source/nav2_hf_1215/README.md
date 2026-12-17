# nav2_hf_1215 — Dec 15 high-fidelity localization campaign (Nav2)

Consolidated from `receptionist` (`go2`) and `receptionist_g1` (`g1`).
Each robot directory contains `runs.csv` (60 rows), `manifest.json`, `protocol.json`,
`requested_configurations.json`, `requested_simulators.json`, `fidelity.json`, and `.configs/`.

| Directory | Source container | Robot | Rows | By simulator | Status counts |
| --- | --- | --- | ---: | --- | --- |
| `go2/` | `receptionist` | Go2 | 60 | 30 mujoco, 30 isaacsim | 50 PASS, 10 FAIL |
| `g1/` | `receptionist_g1` | G1 | 60 | 30 mujoco, 30 isaacsim | 42 PASS, 18 FAIL |

Shared scripts (identical in both containers): `base.sh`, `scan.sh`, `smoke5.sh`, `smoke.py`,
`verify.py`. Container-specific scripts/configs are under `container_scripts/go2/` and
`container_scripts/g1/` (`fidelity.yaml`, `run.sh`, `campaign.sha256`, `versions.json`) because
they differ by robot/map overlay (e.g. `fidelity.yaml` for G1 adds `hall_mu: .../hall/graph`;
`run.sh` uses `--jobs 4 --isaacsim-jobs 2` for G1 vs `--jobs 2 --isaacsim-jobs 1` for Go2).

## `nav2_hf_1215/repo/` vs `efce63f` — IMPORTANT

`nav2_hf_1215/repo/` in the server extract is **NOT** a newer clean branch to overlay onto
`receptionist_sync` (`efce63f`). It is an **older/separate working snapshot**:
- 532 files present in `efce63f` are absent from `nav2_hf_1215/repo/` (including newer camera/rendering/asset
  work, docs, configs, deploy files, and newer localization/eval files such as `eval/results/lio/*`).
- 52 shared files differ from `efce63f`, including `src/rcpt_robot_interface/rcpt_robot_interface/lio_odom.py`,
  `localization_watch.py`, `people_tracker_node.py`, `receptionist_IsaacSim/*`, `receptionist_mujoco/*`,
  `environments/hall_mu/navigation/*`, and `experiments/nav2_vs_alpamayo/run_experiment.py`.
- 141 files exist only in `nav2_hf_1215/repo/`. The meaningful new experimental/localization additions are:
  - `docs/simulation_fidelity.md`
  - `environments/hall_mu/navigation/build_localization.py`
  - `eval/fidelity/{build_graph.py,point_lio/*,tests/*}` and `eval/results/go2_fidelity_estimates.json`
  - `src/rcpt_bringup/rcpt_bringup/{localization.py,point_lio_localization.py,rko_localization.py}`
  - `src/rcpt_bringup/config/fidelity.yaml`, `src/rcpt_bringup/maps/{hall_mu_localization,university_localization}/*`
  - `src/rcpt_common/rcpt_common/{fidelity.py,sensor_errors.py,sensor_occlusion.py,simulation_sensors.py}` (+ tests)
  - `src/rcpt_robot_interface/rcpt_robot_interface/{localization_metrics.py,localization_prior.py,localization_ready.py,localization_supervisor.py,sensor_archive.py,sim_fidelity.py,sim_trace.py,simulated_sensors.py}` (+ tests)
  - experiments/suites suite YAML/JSON files, and G1 MuJoCo asset files (meshes/URDF/XML).

To avoid regressing `efce63f`, **no repo source files from `nav2_hf_1215/repo/` were applied here**.
This diff is documentation-only; the full server overlay can be re-extracted if needed.
