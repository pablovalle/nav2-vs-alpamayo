<div align="center">
  <h1>Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?</h1>
  <h3>Lessons from Testing a Vision-Language-Action Model for Indoor Navigation</h3>
  <p>
    <strong>Pablo Valle</strong><sup>1</sup> &nbsp;·&nbsp;
    <strong>Paola Roggero</strong><sup>1</sup> &nbsp;·&nbsp;
    <strong>Julio Sebastian Zevallos</strong><sup>1</sup><br>
    <strong>Miren Illarramendi</strong><sup>1</sup> &nbsp;·&nbsp;
    <strong>Shaukat Ali</strong><sup>2</sup> &nbsp;·&nbsp;
    <strong>Aitor Arrieta</strong><sup>1</sup>
  </p>
  <p>
    <sup>1</sup>Mondragon University, Spain &nbsp;·&nbsp;
    <sup>2</sup>Simula Research Laboratory, Norway
  </p>
  <p>
    <a href="mailto:pvalle@mondragon.edu">pvalle@mondragon.edu</a> &nbsp;·&nbsp;
    <a href="mailto:paola.roggero@alumni.mondragon.edu">paola.roggero@alumni.mondragon.edu</a> &nbsp;·&nbsp;
    <a href="mailto:juliosebastian.zeval@alumni.mondragon.edu">juliosebastian.zeval@alumni.mondragon.edu</a><br>
    <a href="mailto:millarramendi@mondragon.edu">millarramendi@mondragon.edu</a> &nbsp;·&nbsp;
    <a href="mailto:shaukat@simula.no">shaukat@simula.no</a> &nbsp;·&nbsp;
    <a href="mailto:aarrieta@mondragon.edu">aarrieta@mondragon.edu</a>
  </p>
  <p>
    <a href="https://pablovalle.github.io/nav2-vs-alpamayo/"><img src="https://img.shields.io/badge/Project_Page-Live-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="Project Page"></a>
    <a href="https://arxiv.org/abs/2612.31680"><img src="https://img.shields.io/badge/arXiv-2612.31680-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="arXiv:2612.31680"></a>
    <a href="https://arxiv.org/pdf/2612.31680"><img src="https://img.shields.io/badge/Paper-PDF-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="Paper · PDF"></a>
    <a href="data/paper_540"><img src="https://img.shields.io/badge/Dataset-540_Runs-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="Dataset · 540 Runs"></a>
    <a href="#raw-videos--telemetry-zenodo"><img src="https://img.shields.io/badge/Videos_%26_Telemetry-Zenodo_(20.99_GB)-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="Raw Videos & Telemetry · Zenodo Archive"></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-1d1d1f?style=flat-square&labelColor=3a3a3f" alt="License · MIT"></a>
  </p>
  <p>
    <a href="#overview">Overview</a> &nbsp;·&nbsp;
    <a href="#execution--replication">Execution &amp; Replication</a> &nbsp;·&nbsp;
    <a href="#results">Results</a> &nbsp;·&nbsp;
    <a href="#dataset--scenarios">Dataset &amp; Scenarios</a> &nbsp;·&nbsp;
    <a href="#citation--license">Citation</a>
  </p>
</div>

<div align="center">
  <img src="assets/teaser.png" width="100%" alt="Closed-loop architecture of Nav2, Alpamayo, and Alpamayo + reactive LiDAR shield">
</div>

## Overview
A 540-run closed-loop comparison of **ROS 2 Nav2**, zero-shot **Alpamayo2-Edge-Robotics**, and **Alpamayo + reactive LiDAR shield** across Unitree G1 & Go2 in MuJoCo and NVIDIA Isaac Sim. Four numbers tell the story, all recomputed from the 540-run dataset:

- **76.7% vs. 6.7% PASS** — Nav2 completes 92/120 default-camera runs with 0 falls; zero-shot Alpamayo completes 8/120 with 70.8% collisions and 5 falls.
- **540 closed-loop runs** — 360 default-camera runs (3 approaches × 2 robots × 2 simulators × 6 routes × 5 scenarios) plus 180 G1 camera-ablation runs.
- **8.3% → 43.3% camera jump** — matching the G1 camera to Alpamayo's benchmark setup lifts PASS from 5/60 to 26/60, still below Nav2's 70.0%.
- **70.8% → 75.8% shield regression** — a stop-only reactive LiDAR shield reduces PASS from 8 to 5 and increases falls from 5 to 9 without replanning or policy feedback.

## Execution & Replication
Three paths, from fastest to full reproduction.

### Option A — Verify Paper Tables Locally (5 seconds, no GPU / no Docker)
```bash
git clone https://github.com/pablovalle/nav2-vs-alpamayo.git
cd nav2-vs-alpamayo && python3 scripts/verify_paper_tables.py
```
Outputs `OK: all 404 recomputable assertions match the published paper tables.` (exit code `0`). Both local analysis scripts are pure Python 3 standard library with zero `pip install` requirements:

- `scripts/verify_paper_tables.py` — recomputes **100% of the published tables directly from raw data**: 404 assertions covering all Tables 3–8, **Falls (18/18, `status == "ERROR"` 1:1 with log-confirmed fall events)**, and **OSR(R) (21/21 from the 540 bundled 10 Hz trajectories + canonical map goal poses)**. Trajectories are loaded in memory from `data/paper_540_trajectories/*.tar.xz` (no temp extraction clutter).
- `scripts/generate_paper_report.py` — builds Markdown + CSV summary reports from campaign outputs: `python3 scripts/generate_paper_report.py --inputs data/source/campaign_v2/g1 data/source/campaign_v2/go2 --output-dir /tmp/report`.

### Option B — Run Full Closed-Loop Simulations via Docker Compose (Automated)
**100% self-contained — no private repositories or GitHub tokens required.** Every simulation and study source is vendored in `workspace/` inside this repository.

**Prerequisites**

- Ubuntu/Linux host with Docker Engine and Compose v2.
- NVIDIA GPU (48 GB-class VRAM recommended; 2 GPUs allow separate simulator/Alpamayo GPUs) with a CUDA 12.8-compatible driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- Accepted NVIDIA Isaac Sim EULA (`ISAAC_EULA_ACCEPTED=YES`).
- Optional Hugging Face **read** token with access to [`nvidia/Alpamayo2-Edge-Robotics`](https://huggingface.co/nvidia/Alpamayo2-Edge-Robotics). The model is public, so `HF_TOKEN` is not required; setting it avoids HF Hub anonymous rate limits.

**How the build context works:** `docker/compose.yaml` builds `docker/Dockerfile` with `context: ..` (the repository root). All runtime sources — upstream `src/`, `receptionist_mujoco/`, `receptionist_IsaacSim/`, `environments/`, `experiments/` plus the hardened `scripts/`, `suites/`, and `docker/entrypoint.sh` / `docker/standalone.py` — are vendored under `workspace/`, so the Dockerfile copies them directly from the local build context. No remote checkout, no private repository, and no BuildKit secret or GitHub token is required.

**Configure `docker/.env`** (Compose reads it automatically from the `docker/` project directory):
```bash
cp docker/.env.example docker/.env
sed -i "s/^HOST_UID=.*/HOST_UID=$(id -u)/; s/^HOST_GID=.*/HOST_GID=$(id -g)/" docker/.env
mkdir -p docker/results
```
Set at least these keys in `docker/.env`:
```dotenv
SIM_GPU=0
ALPAMAYO_GPU=0          # set to 1 on a two-GPU host
ISAAC_EULA_ACCEPTED=YES
HF_TOKEN=hf_...         # optional; model is public, token avoids HF rate limits
```
No GitHub token or build secret is needed: all sources are vendored in `workspace/`.

**Build and run** (the first build downloads Isaac Sim 4.5, ROS 2 Humble, PyTorch, and Miniforge; the first Alpamayo start downloads the checkpoint):
```bash
docker compose -f docker/compose.yaml up --build
```
`experiment` waits for the `alpamayo` service to become healthy, then runs the 360-run default-camera pilot (`--stage pilot`). Optional preflight: `docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac`.

Logs stream in the foreground; `Ctrl-C` stops cleanly and the run is resumable with `docker compose -f docker/compose.yaml up -d experiment`. Host outputs land in `docker/results/pilot/`: `runs.csv`, `trajectories/`, `logs/`, `videos/`. Full GPU splits and troubleshooting are in [`docker/README.md`](docker/README.md).

**High-fidelity Nav2 replication:** the image bundles the complete sensor-based Nav2 localization stack used for the 120 paper Nav2 runs — `--fidelity high` with simulated LiDAR/IMU errors and occlusion, **RKO-LIO + SLAM Toolbox** (G1), **Point-LIO + AMCL** (Go2), and **3 prebuilt SLAM maps** (`university_localization/g1`, `hall_mu_localization/g1`, `hall_mu_localization/go2`). All sources, build scripts, configs, and maps are vendored under `workspace/`.

### Option C — Execute Interactively Inside the Docker Container
Start Alpamayo, then open a one-off shell in the `experiment` service (or attach to a running container):
```bash
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --entrypoint bash experiment

# Alternatively, enter a running container:
docker compose -f docker/compose.yaml exec experiment bash
# or: docker exec -it receptionist-nav-study-experiment-1 bash
```
Inside the container (`/opt/receptionist`), use the `receptionist-mujoco` environment explicitly (the container's default `/opt/conda/bin/python3` lacks `pyyaml`) and check the stack:
```bash
source /opt/conda/etc/profile.d/conda.sh
conda activate receptionist-mujoco
cd /opt/receptionist
curl -fsS http://alpamayo:8090/health
```

**Run a single case or subset** with the general runner (`--robots g1|go2`, `--simulators mujoco|isaacsim`, `--approaches nav2|alpamayo_pure|alpamayo_shield`, `--scenarios S0 ...`, repeatable `--case-id`; omit `--case-id` for the whole selected slice; runs are resumable):
```bash
export RCPT_G1_CAMERA_PRESET=normal  # normal | tilted_up | alpamayo_g1_d455 | alpamayo_benchmark
/opt/conda/envs/receptionist-mujoco/bin/python -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage pilot \
  --simulators mujoco \
  --robots g1 \
  --approaches nav2 alpamayo_pure alpamayo_shield \
  --case-id g1-S0-lounge-to-storage_room \
  --reps 1 --jobs 1 --isaacsim-jobs 1 --alpamayo-jobs 1 \
  --video-mode first \
  --conda-root /opt/conda \
  --mujoco-install /opt/rcpt-ros \
  --isaacsim-install /opt/rcpt-ros \
  --isaacsim-env receptionist-mujoco \
  --alpamayo-url http://alpamayo:8090 \
  --output-dir /results
```
For Isaac Sim, change `--simulators mujoco` to `--simulators isaacsim` (or `--simulators mujoco isaacsim`); use `--robots go2` for the quadruped. For the G1 camera ablation, give each preset its own `--output-dir` so runs never mix (the runner also records the preset in `protocol.json` and rejects a mismatch in the same directory):
```bash
export RCPT_G1_CAMERA_PRESET=alpamayo_benchmark
/opt/conda/envs/receptionist-mujoco/bin/python -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage pilot --simulators mujoco --robots g1 --approaches alpamayo_pure \
  --reps 1 --jobs 1 --isaacsim-jobs 1 --alpamayo-jobs 1 --video-mode first \
  --conda-root /opt/conda --mujoco-install /opt/rcpt-ros \
  --isaacsim-install /opt/rcpt-ros --isaacsim-env receptionist-mujoco \
  --alpamayo-url http://alpamayo:8090 \
  --output-dir /results/camera_ablation/benchmark
```
Use `RCPT_G1_CAMERA_PRESET=tilted_up` with `--output-dir /results/camera_ablation/tilted_up`, and `RCPT_G1_CAMERA_PRESET=alpamayo_g1_d455` with `--output-dir /results/camera_ablation/d455`.

**Run the full campaign** (Go2 + G1 + the three G1 camera presets, pure + shield; resumable):
```bash
mkdir -p "$HOME/bin"
cat > "$HOME/bin/receptionist" <<'EOF'
#!/usr/bin/env bash
case "$1" in
  pilot|full) stage="$1"; shift; exec /bin/bash /opt/entrypoint.sh run --stage "$stage" --jobs auto --video-mode first "$@" ;;
  *) exec /bin/bash /opt/entrypoint.sh "$@" ;;
esac
EOF
chmod +x "$HOME/bin/receptionist"
export PATH="$HOME/bin:$PATH"
export CAMPAIGN_RESULTS_BASE=/results/campaign_v2
bash experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh all
```
The campaign driver requires explicit `ISAAC_EULA_ACCEPTED=YES` (it fails fast otherwise). Use `container_g1` / `container_go2` instead of `all` to split the campaign across two GPU containers, or use the `standalone` image where `receptionist` is already on `PATH` (see [`docker/README.md`](docker/README.md)).

**Regenerate summary tables and reports:**
```bash
/opt/conda/envs/receptionist-mujoco/bin/python experiments/nav2_vs_alpamayo/generate_paper_report.py \
  --inputs /results/pilot \
  --output-dir /results/report
```
Writes `/results/report/README.md` and `/results/report/tables/*.csv`.

**Where outputs land** (bind-mounted on the host under `docker/results/`):
```text
/results/pilot/runs.csv
/results/pilot/trajectories/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.csv
/results/pilot/logs/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.log
/results/pilot/videos/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.mp4
```
With `--stage full` the directory is `/results/full/runs.csv`; the full campaign writes `/results/campaign_v2/<block>/pilot/runs.csv` (`go2/`, `g1/`, `g1_cam_alpamayo_benchmark/`, `g1_cam_tilted_up/`, `g1_cam_alpamayo_g1_d455/`).

## Repository Structure
```text
assets/        README teaser, environment and camera figures
data/          paper_540/ analysis CSVs (540 runs), paper_540_trajectories/ 10 Hz trajectories (540 runs in 10 .tar.xz + MANIFEST), source/ provenance, ZENODO_ARCHIVE.md, DATA_DICTIONARY.md
docker/        ROS 2 + MuJoCo + Isaac Sim + Alpamayo container stack incl. high-fidelity Nav2 (README.md)
docs/          GitHub Pages project website source
scripts/       local stdlib checks/reports + in-container runner/analysis scripts and campaign driver
suites/        frozen routes, S0–S4 scenarios, and destination catalogs
workspace/     vendored runtime source tree copied into the Docker images (src/, receptionist_mujoco/, receptionist_IsaacSim/, environments/, experiments/, deploy/)
RESULTS.md     full detailed Tables 3–8 and RQ1–RQ4 findings
```

| Runs locally (Python 3 stdlib only) | Packaged for transparency; runs inside the Docker container (interactive runner/analysis with `/opt/conda/envs/receptionist-mujoco/bin/python`; `alpamayo_server.py` uses the `alpamayo` env) |
|---|---|
| `scripts/verify_paper_tables.py`, `scripts/generate_paper_report.py` | `run_experiment.py`, `analyze_results.py`, `build_suites.py`, `trajectory_metrics.py`, `alpamayo_server.py`, `run_full_campaign_v2.sh` (need `pyyaml`/`numpy`/`scipy`, ROS 2, and upstream `experiments.*` modules) |

## Results
| Slice | Nav2 (PASS / COLL) | Alpamayo (PASS / COLL) | Alpamayo + Shield (PASS / COLL) | Takeaway |
|---|---|---|---|---|
| **Overall** (120 default-camera runs each) | **76.7%** / 5.8% | **6.7%** / 70.8% | **4.2%** / 75.8% | Falls: 0 vs 5 vs 9 |
| **G1 humanoid** (60 runs each) | **70.0%** / 6.7% | **8.3%** / 83.3% | — | Nav2 leads by 61.7 pp |
| **Go2 quadruped** (60 runs each) | **83.3%** / 5.0% | **5.0%** / 58.3% | — | Nav2 leads by 78.3 pp |
| **MuJoCo** (60 runs each) | **73.3%** / 6.7% | **6.7%** / 66.7% | — | Alpamayo 6.7% PASS |
| **IsaacSim** (60 runs each) | **80.0%** / 5.0% | **6.7%** / 75.0% | — | Alpamayo 6.7% PASS |
| **Shield** (120 paired runs) | — | 6.7% → **4.2%** | COLL 70.8% → **75.8%** | Falls 5 → 9, contact 17.8 → 24.1 s |
| **Benchmark camera** (G1, 60 runs) | **70.0%** / 6.7% | 8.3% → **43.3%** | — | Still below Nav2 (70.0%) |

Full detailed **Tables 3–8**, metric definitions, paired-case analyses, and RQ1–RQ4 findings are in [`RESULTS.md`](RESULTS.md). Every published value — including **Falls** (18/18, `status == "ERROR"` log-confirmed) and **OSR(R)** (21/21 from the bundled 10 Hz trajectories and canonical goal poses) — is directly recomputed and asserted by [`scripts/verify_paper_tables.py`](scripts/verify_paper_tables.py) (404 assertions, exit `0`).

## Dataset & Scenarios
`data/paper_540/` contains the exact 540-run analysis dataset (9 CSVs, 49 columns): `default_camera/` (360 runs) and `camera_ablation/` (180 G1 runs). `data/paper_540_trajectories/` bundles **540/540 10 Hz trajectories** (`sim_time_s,x_m,y_m,yaw_rad`, 1,054,652 samples across 10 `.tar.xz` archives totaling 22.7 MB, each < 5 MB) plus `MANIFEST_PAPER_540.csv` and `canonical_goal_poses.json`. `data/source/` preserves frozen archival splits; `data/ZENODO_ARCHIVE.md` documents the 20.99 GB raw video/telemetry record. See [`data/DATA_DICTIONARY.md`](data/DATA_DICTIONARY.md) for the column dictionary, curation recipe, closed-loop protocol, and provenance.

**Camera specs (as executed in the 540 archived runs):** `alpamayo_benchmark` = **512×512 (1:1)**, HFOV 120° (the paper PDF / Table 2 lists 720×720); G1 `normal` = 320×240 with executed HFOV **87.2° IsaacSim / 57.8° MuJoCo** (default 45° vertical FOV); Go2 default camera = 320×240 with executed HFOV **57.8° MuJoCo / 87.2° IsaacSim**; `tilted_up` and `alpamayo_g1_d455` = 640×360, HFOV 90° (both simulators).

<p align="center">
  <img src="assets/g1_mainfloor.webp" width="48%" alt="Unitree G1 humanoid in uni_mainfloor">
  <img src="assets/go2_hall.webp" width="48%" alt="Unitree Go2 quadruped in uni_hall">
  <br>
  <em>Left: Unitree G1 in <code>uni_mainfloor</code> (narrow corridor). Right: Unitree Go2 in <code>uni_hall</code> (multi-zone atrium).</em>
  <br><br>
  <img src="assets/camera_normal.png" width="48%" alt="G1 default camera geometry">
  <img src="assets/camera_benchmark.png" width="48%" alt="G1 benchmark camera geometry">
  <br>
  <em>RQ3 camera sensitivity: G1 default camera (left) vs. Alpamayo benchmark camera (right; PASS 8.3% → 43.3%).</em>
</p>

The frozen suite in `suites/` spans 70 directed routes across two reconstructed buildings (`g1_mainfloor` / `uni_mainfloor`, `hall_mu` / `uni_hall`). The paper uses 6 stratified routes (6.9–48.4 m) × 5 obstacle scenarios = 30 cases per robot and simulator:

| ID | Scenario | Configuration |
|---|---|---|
| `S0` | Clean | Nominal surveyed building with no added movable obstacles. |
| `S1` | Rotated seating | One seating obstacle angled 35–48° into the route boundary. |
| `S2` | Chicane | Two staggered furniture obstacles forcing an S-curve maneuver. |
| `S3` | Low/slim profile | Low coffee table (42.6 cm) or slim queue post. |
| `S4` | Partial blockage | Two obstacles partially blocking the centerline, requiring a wider detour. |

## Raw Videos & Telemetry (Zenodo)
A companion Zenodo record preserves all raw simulation artifacts for the **540 curated paper runs** (~**20.99 GB**; byte-for-byte videos, no re-encoding), documented in [`data/ZENODO_ARCHIVE.md`](data/ZENODO_ARCHIVE.md):

| Artifact | Coverage | Notes |
|---|---:|---|
| Finalized MP4 videos | 527 | Valid ISO-BMFF MP4s (20.30 GB payload), uncompressed `.tar` parts |
| Unfinalized `.part.mp4` recordings | 13 | Included transparently (not playable finalized videos) |
| **Total paper-run video accounting** | **540 / 540** | 527 finalized + 13 partial = every curated paper run |
| Per-run simulator logs | 540 / 540 | Raw logs including all 18/18 fall events |
| Nav2 fidelity telemetry | 120 / 120 | 780 per-run fidelity files for the 60 Go2 + 60 G1 Nav2 runs |
| 10 Hz trajectories | 540 / 540 | Also bundled in this repository under `data/paper_540_trajectories/` |
| Metadata + manifest | 12 pilot dirs | `MANIFEST_PAPER_540.csv`, `SHA256SUMS.txt`, source metadata tarball |

**Zenodo DOI / URL:** will be linked here and via `zenodoUrl` in [`docs/site-config.js`](docs/site-config.js) once the record is published. Until then, [`data/ZENODO_ARCHIVE.md`](data/ZENODO_ARCHIVE.md) provides the full file inventory, member naming, per-run SHA-256 mapping, and `sha256sum -c SHA256SUMS.txt` verification instructions.

## Citation & License
```bibtex
@misc{valle2026alpamayo,
      title={Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},
      author={Pablo Valle and Paola Roggero and Julio Sebastian Zevallos and Miren Illarramendi and Shaukat Ali and Aitor Arrieta},
      year={2026},
      eprint={2612.31680},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2612.31680},
}
```
Paper: [arXiv:2612.31680](https://arxiv.org/abs/2612.31680) · DOI: [10.48550/arXiv.2612.31680](https://doi.org/10.48550/arXiv.2612.31680). Machine-readable metadata is in [`CITATION.cff`](CITATION.cff). Released under the **MIT License** (see [`LICENSE`](LICENSE)); third-party components retain their own licenses.
