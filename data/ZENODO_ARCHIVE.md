# Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation — Raw Simulation Videos & Telemetry (540 Curated Paper Runs)

**Authors:** Pablo Valle, Paola Roggero, Julio Sebastian Zevallos, Miren Illarramendi, Shaukat Ali, Aitor Arrieta

**Companion repository (code, curated tables, verification scripts):** https://github.com/pablovalle/nav2-vs-alpamayo

**Companion paper:** [arXiv:2612.31680](https://arxiv.org/abs/2612.31680) · DOI: [10.48550/arXiv.2612.31680](https://doi.org/10.48550/arXiv.2612.31680)

This Zenodo record contains the complete raw simulation videos, per-run logs, per-run 10 Hz trajectories, and Nav2 fidelity telemetry for the **540 final curated paper runs** (the exact runs indexed by `data/paper_540/` in the companion repository, commit `ff38be4`). No video is re-encoded: all finalized MP4s are archived byte-for-byte in uncompressed `.tar` containers.

## 1. Complete 540/540 accounting

| Artifact | Count | Notes |
|---|---:|---|
| Curated paper runs | **540 / 540** | 360 `default_camera` + 180 `camera_ablation`; all 9 `data/paper_540/` split CSV files |
| Finalized MP4 videos | **527** | Valid ISO-BMFF MP4s (non-empty, valid `ftyp`); 20,299,870,699 B payload; archived in `videos_paper540_part01.tar` … `part04.tar` |
| Unfinalized `.part.mp4` recordings | **13** | Runs whose recorder exited before MP4 finalization (`recording did not produce an MP4`); 449,190,867 B payload; archived separately in `videos_paper540_partial13.tar` (not playable finalized MP4s) |
| Video coverage | **527 + 13 = 540 / 540** | Every curated paper run is accounted for; `video_status` in `MANIFEST_PAPER_540.csv` is `finalized_mp4` (527) or `partial_unfinalized` (13) |
| 10 Hz trajectories | **540 / 540** | 4-column CSV `sim_time_s,x_m,y_m,yaw_rad`; 67,729,229 B uncompressed; 10 `.tar.xz` archives in `trajectories_paper540_xz/` |
| Per-run simulator logs | **540 / 540** | Raw logs (including all 18/18 fall events) in `logs_paper540.tar`; 28,802,772 B payload |
| Nav2 fidelity telemetry | **120 / 120** | All `nav2_hf_1215` per-run `fidelity/` files for the 60 Go2 + 60 G1 curated Nav2 runs (780 files, 182,580,590 B payload) in `telemetry_nav2_fidelity_120runs.tar` |
| Source metadata | 12 pilot dirs | `runs.csv`, `manifest.json`, `protocol.json`, `requested_configurations.json`, `requested_simulators.json`, `fidelity.json`, `.configs/*.json` in `metadata_paper540.tar` |

The 13 partial recordings correspond to 13 curated rows whose `video_error` is `recording did not produce an MP4` (9 default-camera Go2 IsaacSim, 3 default-camera G1 shield IsaacSim, 1 camera-ablation G1 benchmark IsaacSim pure). They are included transparently to reach 13 + 527 = 540 / 540, and must **not** be treated as finalized videos.

## 2. Bundle contents

| File | Bytes | Content |
|---|---:|---|
| `videos_paper540_part01.tar` | 5,063,055,360 | 99 finalized MP4s (byte-for-byte; uncompressed tar) |
| `videos_paper540_part02.tar` | 5,059,225,600 | 97 finalized MP4s |
| `videos_paper540_part03.tar` | 5,068,687,360 | 116 finalized MP4s |
| `videos_paper540_part04.tar` | 5,109,555,200 | 215 finalized MP4s |
| `videos_paper540_partial13.tar` | 449,218,560 | 13 unfinalized `.part.mp4` recordings (`video_status=partial_unfinalized`) |
| `trajectories_paper540_xz/` | 22,667,272 | 10 deterministic `.tar.xz` archives covering 540/540 10 Hz trajectories (5 per source container × paper split) |
| `logs_paper540.tar` | 29,409,280 | 540/540 raw simulator logs |
| `telemetry_nav2_fidelity_120runs.tar` | 183,982,080 | 780 fidelity files for the 120 curated Nav2 runs |
| `metadata_paper540.tar` | 1,976,320 | Source `runs.csv`, `manifest.json`, `protocol.json`, `requested_configurations.json`, `requested_simulators.json`, `fidelity.json`, and `.configs/*.json` for the 12 referenced pilot directories |
| `MANIFEST_PAPER_540.csv` | 407,032 | 540-row mapping of every curated run to its archive members and SHA-256 hashes |
| `ZENODO_README.md` | — | This file |
| `SHA256SUMS.txt` | — | SHA-256 checksums for every other file in the record |

### 10 trajectory archives (`trajectories_paper540_xz/`)

Each `.tar.xz` is grouped by source container and paper split (30–60 CSV files each, all < 3.7 MB):

- `trajectories_receptionist_nav2_go2.tar.xz` (60)
- `trajectories_receptionist_alpamayo_pure_go2.tar.xz` (60)
- `trajectories_receptionist_alpamayo_shield_go2.tar.xz` (60)
- `trajectories_receptionist_d455_g1.tar.xz` (60)
- `trajectories_receptionist_benchmark_g1.tar.xz` (30, MuJoCo)
- `trajectories_receptionist_g1_nav2_g1.tar.xz` (60)
- `trajectories_receptionist_g1_alpamayo_pure_g1.tar.xz` (60)
- `trajectories_receptionist_g1_alpamayo_shield_g1.tar.xz` (60)
- `trajectories_receptionist_g1_tilted_up_g1.tar.xz` (60)
- `trajectories_receptionist_g1_benchmark_g1.tar.xz` (30, IsaacSim)

All 540 trajectory CSVs share the identical schema: `sim_time_s,x_m,y_m,yaw_rad` (10 Hz).

## 3. Archive member naming and manifest

Member paths inside the archives are clean and paper-split oriented:

- Video: `videos/<split>/<simulator>/<environment>/<case_id>_rep<NN>.mp4` (or `.part.mp4` for the 13 unfinalized recordings)
- Trajectory: `trajectories/<split>/<simulator>/<environment>/<case_id>_rep<NN>.csv`
- Log: `logs/<split>/<simulator>/<environment>/<case_id>_rep<NN>.log`

where `<split>` is the exact `data/paper_540/` split name without `.csv` (e.g. `default_camera/nav2_go2`, `camera_ablation/alpamayo_benchmark_g1`), `<simulator>` is `mujoco` or `isaacsim`, `<environment>` is `g1_mainfloor` or `hall_mu`, and `<case_id>_rep<NN>` identifies the run.

`MANIFEST_PAPER_540.csv` has exactly 540 data rows and columns:

`split, run_id, robot, simulator, approach, camera_preset, scenario, status, video_status, video_archive, video_path, video_sha256, trajectory_archive, trajectory_path, trajectory_sha256, log_path`

- `run_id` = `<split>/<simulator>/<environment>/<case_id>_rep<NN>` (540 unique)
- `video_path` / `trajectory_path` / `log_path` are the exact member paths inside the named archives
- `video_sha256` and `trajectory_sha256` are per-file SHA-256 digests of the raw payloads
- `video_status` is `finalized_mp4` (527 rows) or `partial_unfinalized` (13 rows)

## 4. Source provenance

The 540 curated rows were selected from the campaign runs in the two simulation containers (`receptionist` for Go2/MuJoCo-side campaigns and `receptionist_g1` for G1/IsaacSim-side campaigns) using the exact recipe documented in `data/CURATION_MANIFEST.json` of the companion repository:

- Nav2 default rows come from `nav2_hf_1215/{go2,g1}`.
- Alpamayo Pure/Shield default rows come from `campaign_v2/{go2,g1}`, with 6 G1 rows overridden by `campaign_v2_retry22/g1`.
- Camera-ablation Pure G1 rows come from `campaign_v2` camera-ablation splits with retry22 overrides (benchmark: 1 override, d455: 4 overrides, tilted_up: 4 overrides).

The 540 rows in the archives match all 49 columns of the `data/paper_540/` CSV rows exactly. Paths inside each tar drop the original container workspace prefix and use the normalized paper-split naming above; the original container paths for the 12 source pilot directories are recorded in `metadata_paper540.tar` provenance layout (`metadata_paper540/<container>/<workspace-relative path>`).

## 5. Verification

Every file in this record (except `SHA256SUMS.txt` itself) is covered by `SHA256SUMS.txt`. From the root of the extracted/uploaded record directory, verify with:

```bash
sha256sum -c SHA256SUMS.txt
```

All lines must report `OK`. Per-run video and trajectory SHA-256 hashes are also provided directly in `MANIFEST_PAPER_540.csv`.

## 6. License

- **Code and analysis scripts** in the companion repository https://github.com/pablovalle/nav2-vs-alpamayo are released under the **MIT License**.
- **Raw simulation data in this Zenodo record** (videos, `.part.mp4` recordings, trajectories, logs, telemetry, metadata, manifest, README) is released under the **Creative Commons Attribution 4.0 International (CC-BY-4.0)** license.

If you use this dataset, please cite the six authors above and the companion repository.
