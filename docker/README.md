# Docker Deployment Guide

Operational reference for the container stack used in the closed-loop study. For the 5-second
table check and repository overview, see the root [`README.md`](../README.md).

The Dockerfile builds three targets:

| Target | Purpose |
|---|---|
| `alpamayo` | Alpamayo2-Edge-Robotics inference HTTP server (`scripts/alpamayo_server.py`) on port 8090 |
| `experiment` | Headless evaluation worker: ROS 2 Humble + Nav2, MuJoCo, Isaac Sim 4.5, FFmpeg, G1/Go2 assets, ROS overlay, and frozen study suites |
| `standalone` | Single-container image with the `receptionist` CLI (`pilot` / `full` / `analyze` / `check-isaac`) |

The build clones the upstream `receptionist` stack (`experimental_setup` branch, commit-cached)
and overlays the exact study files from this package (`scripts/`, `suites/`,
`docker/entrypoint.sh`, `docker/standalone.py`). Set `GITHUB_TOKEN` only if that checkout is
private; leave it empty when publicly readable.

## 1. Prerequisites

Host requirements: Docker Engine, Compose v2, a CUDA 12.8-compatible NVIDIA driver, and the
NVIDIA Container Toolkit. Conda, ROS 2, Nav2, FFmpeg, MuJoCo, Isaac Sim 4.5, and Alpamayo are
installed inside the images.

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

```bash
install -m 600 docker/.env.example docker/.env
sed -i "s/^HOST_UID=.*/HOST_UID=$(id -u)/; s/^HOST_GID=.*/HOST_GID=$(id -g)/" docker/.env
mkdir -p docker/results
```

Key variables in `docker/.env`:

- `HOST_UID` / `HOST_GID`: owner of bind-mounted results and caches.
- `SIM_GPU` / `ALPAMAYO_GPU`: GPU indices or UUIDs (e.g. `0` and `1` on a two-GPU host).
- `ISAAC_EULA_ACCEPTED=YES`: accept the NVIDIA Isaac Sim EULA (sets `OMNI_KIT_ACCEPT_EULA=YES`).
- `HF_TOKEN`: Hugging Face read token for `nvidia/Alpamayo2-Edge-Robotics`; the checkpoint is
  downloaded on first server start and cached in the `huggingface` volume (`HF_HUB_DISABLE_XET=1`).
- `RESULTS_DIR`: host results directory bind-mounted at `/results` (default `./results`).
- `JOBS`, `ISAACSIM_JOBS`, `ALPAMAYO_JOBS`, `PILOT_TIMEOUT`: parallelism and wall-clock watchdog
  (`PILOT_TIMEOUT=2400` s; the arrival oracle uses 300 s simulated time).
- `SOURCE_STAGE`: defaults to `remote_checkout`; use `local_checkout` with a complete local
  upstream checkout if desired.

## 3. Build and Verify

```bash
docker compose -f docker/compose.yaml config --quiet
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --no-deps experiment run --stage pilot --dry-run > /tmp/rcpt-pilot-commands.txt
```

The first build downloads large dependencies (Isaac Sim 4.5, RoboStack ROS 2 Humble, PyTorch,
Miniforge). `check-isaac` opens and closes Isaac Sim headless without running routes. If the
Alpamayo service does not become healthy, inspect
`docker compose -f docker/compose.yaml logs -f alpamayo`.

## 4. Run the Pilot and Analyze

```bash
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
```

The `experiment` service runs the stratified pilot (`--stage pilot`: 360 default-camera runs
across 3 approaches, 2 robots, 2 simulators, 6 routes, and 5 scenarios). Pause and resume while
keeping `RESULTS_DIR` and the same protocol arguments:

```bash
docker compose -f docker/compose.yaml stop experiment
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

## 5. Full 540-Run Campaign, Camera Ablation, and Standalone Mode

The paper adds three G1 camera presets (`tilted_up`, `alpamayo_g1_d455`,
`alpamayo_benchmark`; Alpamayo pure only, 60 runs each). The resumable driver
`scripts/run_full_campaign_v2.sh` reproduces the complete campaign (720 raw configurations when
both Alpamayo variants run per preset; the paper reports the 540 Alpamayo-pure camera subset plus
Nav2 default).

Two-GPU split (recommended) or sequential:

```bash
bash scripts/run_full_campaign_v2.sh container_g1   # GPU 0: G1
bash scripts/run_full_campaign_v2.sh container_go2  # GPU 1: Go2 + G1 d455
bash scripts/run_full_campaign_v2.sh all            # single container, sequential
```

Standalone container with the `receptionist` CLI on `PATH`:

```bash
docker build -f docker/Dockerfile --target standalone -t receptionist-study:standalone .
docker run -d --init --restart unless-stopped --gpus device=0 --shm-size=4g \
  --name receptionist_g1 receptionist-study:standalone sleep infinity
docker exec -it -e ISAAC_EULA_ACCEPTED=YES -e RCPT_RESULTS_ROOT=/workspace/results/g1 \
  receptionist_g1 receptionist pilot --robots g1 --reps 1 --jobs 6 --isaacsim-jobs 3 --alpamayo-jobs 1
```

Direct all-in-one image run:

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

`RESULTS_DIR` is mounted at `/results` and survives container stop/removal:

```text
results/pilot/runs.csv
results/pilot/trajectories/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.csv
results/pilot/logs/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.log
results/pilot/videos/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.mp4
```

The full campaign writes under `${CAMPAIGN_RESULTS_BASE:-/workspace/results/campaign_v2}/` with
`go2/`, `g1/`, `g1_cam_alpamayo_g1_d455/`, `g1_cam_alpamayo_benchmark/`, and `g1_cam_tilted_up/`.

- **Alpamayo unhealthy:** confirm `HF_TOKEN` has access to the checkpoint and inspect
  `docker compose -f docker/compose.yaml logs -f alpamayo`. The healthcheck has a 20-minute start
  period for the initial model download.
- **Isaac Sim exits immediately:** verify `ISAAC_EULA_ACCEPTED=YES` and run `check-isaac`.
- **User ownership issues:** set `HOST_UID=$(id -u)` and `HOST_GID=$(id -g)` in `docker/.env`.
- **GPU selection:** use `nvidia-smi -L` UUIDs if device indices are ambiguous.
- **Metrics and columns:** see [`data/DATA_DICTIONARY.md`](../data/DATA_DICTIONARY.md).
- **Spanish legacy notes:** see [`README.ES.md`](README.ES.md).
