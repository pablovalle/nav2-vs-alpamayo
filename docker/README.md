# Docker Deployment for the Nav2 vs. Alpamayo Study

This directory contains the exact container recipe used for the closed-loop study. It builds
one image with three targets:

| Target | Purpose |
|---|---|
| `alpamayo` | Alpamayo2-Edge-Robotics inference HTTP server (`scripts/alpamayo_server.py`) on port 8090 |
| `experiment` | Headless evaluation worker: ROS 2 Humble + Nav2, MuJoCo, Isaac Sim 4.5, FFmpeg, MuJoCo G1 assets, Go2 Isaac assets, ROS overlay, and frozen study suites |
| `standalone` | Single-container convenience image (`receptionist` CLI) that starts Alpamayo locally and runs `pilot` / `full` / `analyze` / `check-isaac` |

The Docker build clones the complete `receptionist` robot-stack source (`experimental_setup`
branch, commit-based build cache) and overlays the exact study files shipped in this
replication package (`scripts/`, `suites/`, `docker/entrypoint.sh`, `docker/standalone.py`).
Set `GITHUB_TOKEN` in `docker/.env` if the upstream checkout is private; leave it empty if the
repository is publicly readable.

## 1. Host Prerequisites and GPU Check

Only Docker Engine, Compose v2, a CUDA 12.8-compatible NVIDIA driver, and the NVIDIA Container
Toolkit are required on the host; Conda, ROS 2, Nav2, FFmpeg, MuJoCo, Isaac Sim 4.5, and
Alpamayo are installed inside the images.

```bash
docker info --format '{{.ServerVersion}}'
docker compose version
docker run --rm --gpus all ubuntu:22.04 nvidia-smi \
  --query-gpu=index,uuid,name,memory.total,driver_version --format=csv
```

The host driver must be compatible with Isaac Sim 4.5 and the CUDA 12.8 PyTorch build used by
the Alpamayo server. See the
[Isaac Sim 4.5 requirements](https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/requirements.html)
and [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

## 2. Configure `docker/.env`

```bash
cd nav2-vs-alpamayo
install -m 600 docker/.env.example docker/.env
sed -i "s/^HOST_UID=.*/HOST_UID=$(id -u)/; s/^HOST_GID=.*/HOST_GID=$(id -g)/" docker/.env
mkdir -p docker/results
```

Edit `docker/.env`:

- `HOST_UID` / `HOST_GID`: owner of bind-mounted results and cache directories.
- `SIM_GPU` / `ALPAMAYO_GPU`: GPU index or UUID (default `0` for both; with two GPUs use
  e.g. `SIM_GPU=0` and `ALPAMAYO_GPU=1`).
- `ISAAC_EULA_ACCEPTED=YES` after accepting the NVIDIA Isaac Sim EULA. This exports
  `OMNI_KIT_ACCEPT_EULA=YES` inside the experiment container.
- `HF_TOKEN`: read token for `nvidia/Alpamayo2-Edge-Robotics`
  (<https://huggingface.co/nvidia/Alpamayo2-Edge-Robotics>). The model is downloaded on first
  server start and cached in the `huggingface` Compose volume using resumable HTTPS
  (`HF_HUB_DISABLE_XET=1`).
- `GITHUB_TOKEN`: optional; required only if the cloned upstream source repository is private.
- `RESULTS_DIR`: host results directory bind-mounted at `/results` (default `./results`,
  resolved relative to this `docker/` directory).
- `JOBS`, `ISAACSIM_JOBS`, `ALPAMAYO_JOBS`, `PILOT_TIMEOUT`: parallelism and wall-clock
  watchdog (`PILOT_TIMEOUT=2400` s default; the arrival oracle uses 300 s simulated time).
- `SOURCE_STAGE`: defaults to `remote_checkout` (clone upstream and overlay packaged study
  files). Advanced users with a complete local upstream checkout can set `SOURCE_STAGE=local_checkout`.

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
Alpamayo service does not become healthy, inspect `docker compose -f docker/compose.yaml logs -f alpamayo`.

## 4. Run the Pilot and Analyze

```bash
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
```

The Compose `experiment` command runs the stratified pilot (`--stage pilot`, MuJoCo + Isaac
Sim, one repetition per configuration; 360 default-camera runs across 3 approaches, 2 robots,
2 simulators, 6 routes, and 5 scenarios). Pause and resume by keeping `RESULTS_DIR` and the
same protocol arguments:

```bash
docker compose -f docker/compose.yaml stop experiment
docker compose -f docker/compose.yaml up -d experiment
```

After completion, generate the analysis report:

```bash
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

## 5. Full 540-Run Campaign and Camera Ablation

The paper additionally evaluates three G1 camera presets (`tilted_up`, `alpamayo_g1_d455`,
`alpamayo_benchmark`; Alpamayo pure only, 60 runs each). The resumable driver
`scripts/run_full_campaign_v2.sh` reproduces the complete campaign (default runs plus camera
ablation, 720 raw configurations when both Alpamayo variants are executed per camera preset;
the paper reports the 540 Alpamayo-pure camera subset plus Nav2 default).

Two-GPU split (recommended):

```bash
# Container on GPU 0 (G1):
bash scripts/run_full_campaign_v2.sh container_g1
# Container on GPU 1 (Go2 + G1 d455):
bash scripts/run_full_campaign_v2.sh container_go2
# Or everything sequentially in one container:
bash scripts/run_full_campaign_v2.sh all
```

Inside a `standalone` target container the `receptionist` CLI is on `PATH`:

```bash
docker build -f docker/Dockerfile --target standalone -t receptionist-study:standalone .
docker run -d --init --restart unless-stopped --gpus device=0 --shm-size=4g \
  --name receptionist_g1 receptionist-study:standalone sleep infinity
docker exec -it -e ISAAC_EULA_ACCEPTED=YES -e RCPT_RESULTS_ROOT=/workspace/results/g1 \
  receptionist_g1 receptionist pilot --robots g1 --reps 1 --jobs 6 --isaacsim-jobs 3 --alpamayo-jobs 1
```

For a direct Docker run of the all-in-one image:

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
workspace caches under `/workspace/cache`, writes logs to `/workspace/results/alpamayo.log`,
and resumes from existing results on rerun. If `--isaacsim-jobs auto` saturates VRAM while
sharing a GPU with Alpamayo, limit concurrency with
`receptionist pilot --isaacsim-jobs 1 --alpamayo-jobs 2`. Use a fresh `RCPT_RESULTS_ROOT`
directory to avoid mixing runs from different protocols.

## 6. Output Layout

`RESULTS_DIR` is mounted at `/results`. Results survive container stop/removal. Per-run CSVs,
trajectories, logs, and videos are organized as:

```text
results/pilot/runs.csv
results/pilot/trajectories/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.csv
results/pilot/logs/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.log
results/pilot/videos/<simulator>/<robot>/<approach>/<environment>/<case>_rep01.mp4
```

The full campaign writes under `${CAMPAIGN_RESULTS_BASE:-/workspace/results/campaign_v2}/`
with subdirectories `go2/`, `g1/`, `g1_cam_alpamayo_g1_d455/`, `g1_cam_alpamayo_benchmark/`,
and `g1_cam_tilted_up/`.

For metric definitions, suite options, protocol flags, and paired analysis details, see the
experiment documentation inside the upstream stack (`experiments/nav2_vs_alpamayo/README.md`),
`data/DATA_DICTIONARY.md`, and the root [`README.md`](../README.md).

## Original Deployment Notes (Español)

This file combines the English replication-package instructions above with the original
deployment guide below. Path references to `deploy/nav2_vs_alpamayo` correspond to this
package's `docker/` directory, and `experiments/nav2_vs_alpamayo` corresponds to the upstream
checkout populated by the Docker build or to this package's `scripts/` + `suites/`.

### Un Dockerfile y un volumen de trabajo

El build clona `experimental_setup` dentro de la imagen. Pasa un token de GitHub con lectura
del repo privado como secreto de BuildKit si es necesario. El código y las dependencias se
quedan en la imagen.

```bash
docker build --secret id=github_token,env=GITHUB_TOKEN -t receptionist-study -f docker/Dockerfile .
docker run --init -it --gpus all --shm-size=4g --name receptionist-study \
  -e ISAAC_EULA_ACCEPTED=YES -v TU_VOLUMEN:/workspace receptionist-study bash
```

Antes del build, `GITHUB_TOKEN` debe estar disponible en el entorno. Para actualizar la copia
de la rama en un build posterior, añade `--build-arg SOURCE_REFRESH=<nuevo-valor>`. Usa
`ISAAC_EULA_ACCEPTED=YES` si aceptaste la licencia de NVIDIA.
[Licencia de NVIDIA](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/)

Sustituye `TU_VOLUMEN` por el volumen que ya usas o por la ruta absoluta de un montaje
existente con permiso de escritura. Si necesitas ajustar el propietario que usa la imagen,
pasa `--build-arg HOST_UID=...` y `--build-arg HOST_GID=...` al build. Dentro de Bash,
configura `HF_TOKEN` si tu checkpoint de Alpamayo lo requiere y ejecuta:

```bash
read -rsp 'Token de Hugging Face: ' HF_TOKEN; printf '\n'
export HF_TOKEN
receptionist check-isaac
receptionist pilot
```

### Alternativa con Docker Compose

Compose crea dos servicios. `experiment` ejecuta MuJoCo e Isaac Sim 4.5 en modo headless y
compila el overlay ROS. `alpamayo` sirve el modelo en la red privada de Compose. La
compilación prepara las suites y descarga los assets del G1 y el Go2 que faltan en Git. Conda
vive dentro de las imágenes.

```bash
docker compose -f docker/compose.yaml config --quiet
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --no-deps experiment run --stage pilot --dry-run > /tmp/rcpt-pilot-commands.txt
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

Para la fase completa, aplica la política de repeticiones recomendada por el informe.
Ejemplo adaptativo:

```bash
docker compose -f docker/compose.yaml run -d --name rcpt-study-full experiment run \
  --stage full --simulators mujoco isaacsim --reps 3 --adaptive-max-reps 5 \
  --timeout-s 300 --jobs auto --isaacsim-jobs 1 --alpamayo-jobs 2 --video-mode first
docker logs -f rcpt-study-full
```

Para reanudar ese contenedor detenido, usa `docker start rcpt-study-full`. Para analizarlo:

```bash
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage full --recompute-trajectories
```

[Protocolo, métricas y opciones del experimento](../data/DATA_DICTIONARY.md)
