# Docker Deployment Guide

Operational reference for the container stack used in the closed-loop study. For the 5-second
paper-table check and repository overview, see the root [`README.md`](../README.md).

The Dockerfile builds three targets:

| Target | Purpose |
|---|---|
| `alpamayo` | Alpamayo2-Edge-Robotics inference HTTP server (`scripts/alpamayo_server.py`) on port 8090 |
| `experiment` | Headless evaluation worker: ROS 2 Humble + Nav2, MuJoCo, Isaac Sim 4.5, FFmpeg, G1/Go2 assets, ROS overlay, and frozen study suites |
| `standalone` | Single-container image with the `receptionist` CLI (`pilot` / `full` / `analyze` / `check-isaac`) and a local Alpamayo server |

**Build context:** `docker/compose.yaml` builds `docker/Dockerfile` with `context: ..` (the
repository root). The default `remote_checkout` stage clones upstream
`isibek04/receptionist` (`experimental_setup`) and overlays the exact study files from this
package (`scripts/`, `suites/`, `docker/entrypoint.sh`, `docker/standalone.py`), using
`docker/Dockerfile.dockerignore` to keep the context small. No external ROS 2 workspace is
required. Set `SOURCE_STAGE=local_checkout` in `docker/.env` only if a complete local upstream
workspace (`src/`, `receptionist_mujoco/`, `receptionist_IsaacSim/`, `environments/`,
`experiments/`, `deploy/`) is present at the repository root. Set `GITHUB_TOKEN` only if that
upstream checkout is private; leave it empty when publicly readable.

## 1. Prerequisites

Ubuntu/Linux host with Docker Engine, Compose v2, a CUDA 12.8-compatible NVIDIA driver, and the
NVIDIA Container Toolkit. Conda, ROS 2, Nav2, FFmpeg, MuJoCo, Isaac Sim 4.5, and Alpamayo are
installed inside the images. You also need a Hugging Face **read** token with access to
`nvidia/Alpamayo2-Edge-Robotics` and an accepted NVIDIA Isaac Sim EULA
(`ISAAC_EULA_ACCEPTED=YES`).

```bash
docker info --format '{{.ServerVersion}}'
docker compose version
docker run --rm --gpus all ubuntu:22.04 nvidia-smi \
  --query-gpu=index,uuid,name,memory.total,driver_version --format=csv
```

GPUs: one 48 GB-class GPU is recommended; two GPUs allow one Alpamayo server and one simulation
worker per GPU (`SIM_GPU` / `ALPAMAYO_GPU`). A single GPU works with `ISAACSIM_JOBS=1` and
`ALPAMAYO_JOBS=1`. See the
[Isaac Sim 4.5 requirements](https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/requirements.html)
and [NVIDIA Container Toolkit guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

## 2. Configure `docker/.env`

Compose loads `docker/.env` automatically (project directory `docker/`):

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
GITHUB_TOKEN=           # optional; only needed for a private upstream checkout
```

Other variables in `docker/.env`:

- `HOST_UID` / `HOST_GID`: owner of bind-mounted results and caches.
- `SIM_GPU` / `ALPAMAYO_GPU`: GPU indices or UUIDs (e.g. `0` and `1` on a two-GPU host).
- `ISAAC_EULA_ACCEPTED=YES`: accept the NVIDIA Isaac Sim EULA (sets `OMNI_KIT_ACCEPT_EULA=YES`).
- `HF_TOKEN`: Hugging Face read token; the checkpoint is downloaded on first server start and
  cached in the `huggingface` volume (`HF_HUB_DISABLE_XET=1`).
- `RESULTS_DIR`: host results directory bind-mounted at `/results` (default `./results`,
  relative to `docker/`, i.e. `docker/results`).
- `JOBS`, `ISAACSIM_JOBS`, `ALPAMAYO_JOBS`, `PILOT_TIMEOUT`: parallelism and wall-clock watchdog
  (`PILOT_TIMEOUT=2400` s; the arrival oracle uses 300 s simulated time).
- `SOURCE_STAGE`: defaults to `remote_checkout`; use `local_checkout` with a complete local
  upstream checkout if desired.

If your Compose version reports `GITHUB_TOKEN` as unset, run `export GITHUB_TOKEN=""` before
`docker compose` (or export a real token for a private checkout).

## 3. Option B — Build and Run via Docker Compose (Automated)

Build and launch the full stack (the first build downloads Isaac Sim 4.5, RoboStack ROS 2 Humble,
PyTorch, Miniforge; the first Alpamayo start downloads the checkpoint):

```bash
docker compose -f docker/compose.yaml up --build
```

`experiment` waits for the `alpamayo` service healthcheck, then runs the stratified pilot
(`--stage pilot`: 360 default-camera runs across 3 approaches, 2 robots, 2 simulators, 6 routes,
and 5 scenarios). Logs stream in the foreground; `Ctrl-C` stops cleanly and the run resumes with
the same `RESULTS_DIR` and arguments:

```bash
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
docker compose -f docker/compose.yaml stop experiment
docker compose -f docker/compose.yaml up -d experiment
```

Useful preflight and analysis commands:

```bash
docker compose -f docker/compose.yaml config --quiet
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml run --rm --no-deps experiment run --stage pilot --dry-run > /tmp/rcpt-pilot-commands.txt
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

`check-isaac` opens and closes Isaac Sim headless without running routes. If the Alpamayo
service does not become healthy, inspect
`docker compose -f docker/compose.yaml logs -f alpamayo` (the healthcheck allows a 20-minute
start period for the initial model download).

## 4. Option C — Execute Interactively Inside the Container

Start Alpamayo and open a one-off shell in the `experiment` service, or attach to a running
container:

```bash
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --entrypoint bash experiment

# Alternatively, enter a running container:
docker compose -f docker/compose.yaml exec experiment bash
# or: docker exec -it receptionist-nav-study-experiment-1 bash
```

Inside the container (`/opt/receptionist`), activate the ROS 2 / Python environment and check the
services:

```bash
source /opt/conda/etc/profile.d/conda.sh
conda activate receptionist-isaacsim
cd /opt/receptionist
curl -fsS http://alpamayo:8090/health
```

Run a single case or subset with the general runner (`--robots g1|go2`,
`--simulators mujoco|isaacsim`, `--approaches nav2|alpamayo_pure|alpamayo_shield`,
`--scenarios S0 ...`, repeatable `--case-id`; omit `--case-id` for the full selected slice;
runs are resumable):

```bash
export RCPT_G1_CAMERA_PRESET=normal  # normal | tilted_up | alpamayo_g1_d455 | alpamayo_benchmark
python3 -m experiments.nav2_vs_alpamayo.run_experiment \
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

Add `--simulators isaacsim`, switch `--robots go2`, or set
`RCPT_G1_CAMERA_PRESET=alpamayo_benchmark` with `--robots g1 --approaches alpamayo_pure` for the
camera ablation. Use `--stage full` instead of `pilot` for the full-stage manifest.

Regenerate summary tables and reports (pure Python standard library):

```bash
python3 experiments/nav2_vs_alpamayo/generate_paper_report.py \
  --inputs /results/pilot \
  --output-dir /results/report
```

## 5. Full 540-Run Campaign and Standalone Mode

The paper adds three G1 camera presets (`tilted_up`, `alpamayo_g1_d455`,
`alpamayo_benchmark`; Alpamayo pure only, 60 runs each). The resumable driver
`run_full_campaign_v2.sh` reproduces the complete campaign (720 raw configurations when both
Alpamayo variants run per preset; the paper reports the 540 Alpamayo-pure camera subset plus
Nav2 default). It calls the `receptionist` CLI, which is on `PATH` in the `standalone` image; in
the `experiment` container expose the entrypoint with a small wrapper first:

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

Split across two GPU containers in parallel (recommended, ~2x faster) or run sequentially:

```bash
bash experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_g1   # GPU 0: G1 + benchmark + tilted_up
bash experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_go2  # GPU 1: Go2 + G1 d455
bash experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh all            # single container, sequential
```

Standalone container with the `receptionist` CLI on `PATH` (default results root
`/workspace/results`, campaign root `/workspace/results/campaign_v2`):

```bash
docker build --secret id=github_token,env=GITHUB_TOKEN \
  -f docker/Dockerfile --target standalone -t receptionist-study:standalone .
docker run -d --init --restart unless-stopped --gpus device=0 --shm-size=4g \
  --name receptionist_g1 receptionist-study:standalone sleep infinity
docker exec -it -e ISAAC_EULA_ACCEPTED=YES -e RCPT_RESULTS_ROOT=/workspace/results/g1 \
  receptionist_g1 receptionist pilot --robots g1 --reps 1 --jobs 6 --isaacsim-jobs 3 --alpamayo-jobs 1
```

Direct all-in-one standalone image run:

```bash
docker build --secret id=github_token,env=GITHUB_TOKEN -t receptionist-study -f docker/Dockerfile .
docker run --init -it --gpus all --shm-size=4g --name receptionist-study \
  -e ISAAC_EULA_ACCEPTED=YES -e HF_TOKEN="$HF_TOKEN" \
  -v "$PWD/docker/results:/workspace/results" receptionist-study bash
receptionist check-isaac
receptionist pilot
receptionist analyze --stage pilot
```

Inside the standalone container, `receptionist pilot` starts the local Alpamayo server, prepares
caches under `/workspace/cache`, writes logs to `/workspace/results/alpamayo.log`, and resumes
from existing results on rerun. If `--isaacsim-jobs auto` saturates VRAM while sharing a GPU with
Alpamayo, limit concurrency (`--isaacsim-jobs 1 --alpamayo-jobs 2`). Use a fresh
`RCPT_RESULTS_ROOT` directory when changing protocols.

## 6. Output Layout and Troubleshooting

For the Compose stack, `RESULTS_DIR` is mounted at `/results` and survives container
stop/removal. Results are written under `/results/<stage>/` (host: `docker/results/<stage>/`):

```text
/results/pilot/runs.csv
/results/pilot/trajectories/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.csv
/results/pilot/logs/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.log
/results/pilot/videos/<simulator>/<robot>/<approach>/<environment>/<case_id>_rep01.mp4
```

The full campaign writes under `${CAMPAIGN_RESULTS_BASE:-/workspace/results/campaign_v2}/` with
one `pilot/` subdirectory per block: `go2/pilot/`, `g1/pilot/`,
`g1_cam_alpamayo_g1_d455/pilot/`, `g1_cam_alpamayo_benchmark/pilot/`, and
`g1_cam_tilted_up/pilot/`. To build the combined report from campaign outputs:

```bash
python3 experiments/nav2_vs_alpamayo/generate_paper_report.py \
  --inputs /results/campaign_v2/go2 /results/campaign_v2/g1 \
  --camera-ablation tilted_up=/results/campaign_v2/g1_cam_tilted_up \
    alpamayo_g1_d455=/results/campaign_v2/g1_cam_alpamayo_g1_d455 \
    alpamayo_benchmark=/results/campaign_v2/g1_cam_alpamayo_benchmark \
  --output-dir /results/report
```

- **Alpamayo unhealthy:** confirm `HF_TOKEN` has access to the checkpoint and inspect
  `docker compose -f docker/compose.yaml logs -f alpamayo`. The healthcheck has a 20-minute start
  period for the initial model download.
- **Isaac Sim exits immediately:** verify `ISAAC_EULA_ACCEPTED=YES` and run `check-isaac`.
- **User ownership issues:** set `HOST_UID=$(id -u)` and `HOST_GID=$(id -g)` in `docker/.env`.
- **GPU selection:** use `nvidia-smi -L` UUIDs if device indices are ambiguous.
- **Metrics and columns:** see [`data/DATA_DICTIONARY.md`](../data/DATA_DICTIONARY.md).
- **Spanish legacy notes:** see [`README.ES.md`](README.ES.md).
