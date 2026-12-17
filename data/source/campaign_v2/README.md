# campaign_v2 — consolidated results (both server containers)

Consolidated from the two running Docker containers (`receptionist` and `receptionist_g1`).
Each result directory mirrors `pilot_stratified_360/` layout: `runs.csv`, `manifest.json`,
`protocol.json`, `requested_configurations.json`, `requested_simulators.json`, and `.configs/*.json`
(container `pilot/` nesting is flattened).

| Directory | Source container | Robot / camera | Rows | Status counts |
| --- | --- | --- | ---: | --- |
| `go2/` | `receptionist` | Go2, Nav2 + Alpamayo Pure/Shield, both simulators | 180 | 60 PASS, 114 FAIL, 6 ERROR |
| `g1/` | `receptionist_g1` | G1 normal camera, Nav2 + Alpamayo Pure/Shield, both simulators | 180 | 53 PASS, 119 FAIL, 8 ERROR |
| `camera_ablation/alpamayo_g1_d455/` | `receptionist` | G1 camera -24.5 deg / 1.32 m / 90 deg | 120 | 6 PASS, 112 FAIL, 2 ERROR |
| `camera_ablation/tilted_up/` | `receptionist_g1` | G1 camera 0 deg / 1.18 m / 90 deg | 120 | 5 PASS, 108 FAIL, 7 ERROR |
| `camera_ablation/alpamayo_benchmark/` | **merged both** | G1 camera 0 deg / 0.88 m / 120 deg, 512x512 | **120** | 41 PASS, 77 FAIL, 2 ERROR |

## `camera_ablation/alpamayo_benchmark/` provenance

- `runs.csv`: clean merge of 60 `mujoco` rows from `receptionist` + 60 `isaacsim` rows from
  `receptionist_g1` (exact 49-column header preserved, 120 unique keys:
  `simulator, robot, approach, environment, case_id, rep`, zero duplicates).
- `manifest.json`: byte-identical across both containers (same sha256).
- `protocol.json`: identical except container-specific `mujoco_g1_root` path; canonical merge keeps
  the `receptionist` value (`/opt/receptionist/receptionist_mujoco/assets/unitree_rl_gym`) and both
  originals are preserved under `splits/`.
- `requested_configurations.json` / `requested_simulators.json`: differed because each container
  requested its own simulator; merged files are the deduplicated union (`["isaacsim", "mujoco"]`).
- `splits/receptionist_mujoco/` and `splits/receptionist_g1/` keep the exact original per-container
  metadata, CSVs, and config files for provenance.

## Excluded artifacts

Lock files (`.checkpoint.lock`, `run.lock`), `runs.csv.bak_*` backups, raw trajectory/video files,
and raw container logs were excluded. See `logs/README.md`.
