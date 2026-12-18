<div align="center">
  <h1>Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?</h1>
  <p><em>Lessons from Testing a Vision-Language-Action Model for Indoor Navigation</em></p>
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
    <a href="https://pablovalle.github.io/nav2-vs-alpamayo/"><img src="https://img.shields.io/badge/Project_Page-Live-4F8FD1?style=flat-square" alt="Project Page"></a>
    <!-- Replace #citation--license with the paper PDF / arXiv URL once published. -->
    <a href="#citation--license"><img src="https://img.shields.io/badge/Paper-Coming_Soon-B31B1B?style=flat-square" alt="Paper (Coming Soon)"></a>
    <a href="data/paper_540"><img src="https://img.shields.io/badge/Dataset-540_Runs-FFD21E?style=flat-square" alt="Dataset · 540 Runs"></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-287745?style=flat-square" alt="License · MIT"></a>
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
Outputs `OK: all 333 recomputable assertions match the published paper tables.` (exit code `0`). Both local analysis scripts are pure Python 3 standard library with zero `pip install` requirements:

- `scripts/verify_paper_tables.py` — recomputes the 333 published assertions.
- `scripts/generate_paper_report.py` — builds Markdown + CSV summary reports from campaign outputs: `python3 scripts/generate_paper_report.py --inputs data/source/campaign_v2/g1 data/source/campaign_v2/go2 --output-dir /tmp/report`.

### Option B — Run Full Closed-Loop Simulations via Docker Compose (Automated)
**Prerequisites**

- Ubuntu/Linux host with Docker Engine and Compose v2.
- NVIDIA GPU (48 GB-class VRAM recommended; 2 GPUs allow separate simulator/Alpamayo GPUs) with a CUDA 12.8-compatible driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- Hugging Face **read** token with access to [`nvidia/Alpamayo2-Edge-Robotics`](https://huggingface.co/nvidia/Alpamayo2-Edge-Robotics).
- Accepted NVIDIA Isaac Sim EULA (`ISAAC_EULA_ACCEPTED=YES`).
- `GITHUB_TOKEN` with read access to `isibek04/receptionist` (required while that upstream repository is private; optional only once it is public). Export it in the shell that invokes Compose.

**How the build context works:** `docker/compose.yaml` builds `docker/Dockerfile` with `context: ..` (the repository root). The default `SOURCE_STAGE=remote_checkout` fetches a pinned `isibek04/receptionist` commit through a BuildKit secret and overlays the exact study files shipped here (`scripts/`, `suites/`, `docker/entrypoint.sh`, `docker/standalone.py`); no external ROS 2 workspace is needed. `SOURCE_STAGE=local_checkout` is only for building from a full upstream `receptionist` checkout (with upstream `src/`, `receptionist_mujoco/`, `receptionist_IsaacSim/`, `environments/`, `experiments/`, `deploy/` at the build-context root); the package overlay is still applied, and the replication package alone cannot use `local_checkout`.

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
HF_TOKEN=hf_...         # read token for nvidia/Alpamayo2-Edge-Robotics
GITHUB_TOKEN=ghp_...    # required while isibek04/receptionist is private; optional once public
```
Export `GITHUB_TOKEN` in the invoking shell too, because Compose build secrets read the host environment rather than only `.env` (e.g. `export GITHUB_TOKEN=ghp_...`, or `set -a; source docker/.env; set +a`).

**Build and run** (the first build downloads Isaac Sim 4.5, ROS 2 Humble, PyTorch, and Miniforge; the first Alpamayo start downloads the checkpoint):
```bash
docker compose -f docker/compose.yaml up --build
```
`experiment` waits for the `alpamayo` service to become healthy, then runs the 360-run default-camera pilot (`--stage pilot`). Optional preflight: `docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac`.

Logs stream in the foreground; `Ctrl-C` stops cleanly and the run is resumable with `docker compose -f docker/compose.yaml up -d experiment`. Host outputs land in `docker/results/pilot/`: `runs.csv`, `trajectories/`, `logs/`, `videos/`. Full GPU splits and troubleshooting are in [`docker/README.md`](docker/README.md).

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
data/          paper_540/ analysis CSVs (540 runs), source/ provenance, DATA_DICTIONARY.md
docker/        ROS 2 + MuJoCo + Isaac Sim + Alpamayo container stack (README.md)
docs/          GitHub Pages project website source
scripts/       local stdlib checks/reports + in-container runner/analysis scripts and campaign driver
suites/        frozen routes, S0–S4 scenarios, and destination catalogs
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

Full detailed **Tables 3–8**, metric definitions, paired-case analyses, and RQ1–RQ4 findings are in [`RESULTS.md`](RESULTS.md). `Falls` and `OSR` are telemetry/trajectory metrics reported from the paper; every other value is asserted by [`scripts/verify_paper_tables.py`](scripts/verify_paper_tables.py).

## Dataset & Scenarios
`data/paper_540/` contains the exact 540-run analysis dataset (9 CSVs, 49 columns): `default_camera/` (360 runs) and `camera_ablation/` (180 G1 runs). `data/source/` preserves frozen archival splits; see [`data/DATA_DICTIONARY.md`](data/DATA_DICTIONARY.md) for the column dictionary, curation recipe, closed-loop protocol, and provenance.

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

## Citation & License
```bibtex
@misc{valle2026alpamayo,
  title   = {Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},
  author  = {Pablo Valle and Paola Roggero and Julio Sebastian Zevallos and Miren Illarramendi and Shaukat Ali and Aitor Arrieta},
  year    = {2026},
  version = {v1.0},
  note    = {Preprint and replication package},
  url     = {https://pablovalle.github.io/nav2-vs-alpamayo/}
}
```
Machine-readable metadata is in [`CITATION.cff`](CITATION.cff). Released under the **MIT License** (see [`LICENSE`](LICENSE)); third-party components retain their own licenses.
