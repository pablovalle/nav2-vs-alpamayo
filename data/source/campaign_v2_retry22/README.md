# campaign_v2_retry22 — retry of selected MuJoCo/G1 infrastructure failures

Four split directories mirror `pilot_stratified_360/` layout (`runs.csv`, metadata, `.configs/`):

| Directory | Source container | Rows | Status counts |
| --- | --- | ---: | --- |
| `g1/` | `receptionist_g1` | 7 | 1 PASS, 5 FAIL, 1 ERROR |
| `g1_cam_tilted_up/` | `receptionist_g1` | 7 | 1 PASS, 5 FAIL, 1 ERROR |
| `g1_cam_alpamayo_g1_d455/` | `receptionist` | 5 | 5 FAIL |
| `g1_cam_alpamayo_benchmark/` | `receptionist` | 3 | 1 PASS, 2 FAIL |

Total: 22 retried attempts (8 from `receptionist`, 14 from `receptionist_g1`), matching
`repro/retry22/cases.json`.

`repro/retry22/` contains the clean reproduction metadata (`build.py`, `cases.json`, `run.py`,
`run.sh`, `overlay.sha256`). These files were byte-identical across both containers.
`run.lock` and the generated Python source overlay are intentionally excluded; `build.py` recreates
the overlay from `/opt/receptionist` and `overlay.sha256` records the patched
`rcpt_robot_interface/alpamayo_escort.py` digest.
Raw logs are summarized in `logs/README.md`.
