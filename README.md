# Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?

### Lessons from Testing a Vision-Language-Action Model for Indoor Navigation

<!-- =====================================================================
     EDIT AUTHORS HERE — 1-minute manual edit block before publishing.
     Replace all placeholders below with author names, affiliations, and links.
     ===================================================================== -->
**Authors:** <!-- EDIT AUTHORS HERE: e.g. First A. Last^1, Second B. Author^2 -->
**Affiliations:** <!-- EDIT AUTHORS HERE: e.g. ^1 Department, University; ^2 Department, Institution -->
**Paper PDF:** <!-- EDIT PAPER PDF URL HERE (add PDF manually, e.g. ./Nav2_vs_Alpamayo.pdf or arXiv/DOI URL) -->
**Project Website:** [https://pablovalle.github.io/nav2-vs-alpamayo/](https://pablovalle.github.io/nav2-vs-alpamayo/)
**Replication Package Version:** v1.0 (December 2026)

---

## Abstract

Vision-Language-Action (VLA) models aim to guide autonomous robots directly from RGB observations and natural-language instructions without requiring prebuilt maps. NVIDIA recently introduced Alpamayo 2 Edge for Robotics and reported strong results on indoor route-following and object-goal navigation benchmarks. However, independent closed-loop evaluations comparing foundation VLA navigation against conventional modular stacks in realistic robotic setups remain limited. To this end, this paper presents an empirical comparison of zero-shot Alpamayo, Alpamayo wrapped with a reactive LiDAR safety shield (Alpamayo + shield), and a modular ROS 2 Nav2 baseline across two legged robots (the Unitree G1 humanoid and the Unitree Go2 quadruped), two simulators (MuJoCo and NVIDIA IsaacSim), two reconstructed buildings, six routes, and five unmapped obstacle scenarios across 540 closed-loop simulations, including 360 default-camera runs and 180 G1 camera-configuration runs. Under default cameras and a 0.60 m collision-free criterion, Nav2 achieved 76.7% success with zero falls, whereas Alpamayo reached 6.7% and collided in 70.8% of runs. Adding Nav2's reactive LiDAR shield worsened results, dropping success to 4.2% while increasing collisions and falls. Matching the G1 camera to Alpamayo's benchmark setup raised success from 8.3% to 43.3%, still below Nav2 (70.0%), and relaxing the arrival radius up to 5.0 m showed the same conclusions. These results favor modular navigation for the mapped indoor routes evaluated and demonstrate how aggregate success rates can conceal regressions, physical collisions, and sensitivity to deployment configurations.

## Key Results Summary

All numbers below are recomputed and asserted from the packaged `data/paper_540/` CSVs by
`scripts/verify_paper_tables.py` (all 333 recomputable assertions pass; `Falls` and `OSR`
require telemetry/trajectories and are reported from the paper).

| RQ | Split / comparison | Nav2 | Alpamayo (zero-shot) | Alpamayo + shield |
|---|---|---|---|---|
| **RQ1.1** | Overall default camera (120 runs each) | **76.7% PASS** (92/120), ARR 82.5% (99), COLL 5.8% (7), 0 falls, SPL 0.76, Err 3.79/0.18 m, Time 82.2 s / Pace 3.66 s·m⁻¹ | **6.7% PASS** (8/120), ARR 12.5% (15), COLL 70.8% (85), 5 falls (4.2%), SPL 0.08, Err 13.29/11.91 m, Time 156.0 s / Pace 7.22 s·m⁻¹ | **4.2% PASS** (5/120), ARR 7.5% (9), COLL 75.8% (91), 9 falls (7.5%), SPL 0.06, Err 13.98/13.60 m |
| **RQ1.2** | G1 humanoid (60 runs each) | **70.0%** (42/60), ARR 78.3% (47), COLL 6.7% (4) | **8.3%** (5/60), ARR 18.3% (11), COLL 83.3% (50), 3 falls | — |
| **RQ1.2** | Go2 quadruped (60 runs each) | **83.3%** (50/60), ARR 86.7% (52), COLL 5.0% (3) | **5.0%** (3/60), ARR 6.7% (4), COLL 58.3% (35), 2 falls | — |
| **RQ1.3** | MuJoCo (60 runs each) | **73.3%** (44/60), ARR 80.0% (48) | **6.7%** (4/60), ARR 13.3% (8) | — |
| **RQ1.3** | IsaacSim (60 runs each) | **80.0%** (48/60), ARR 85.0% (51) | **6.7%** (4/60), ARR 11.7% (7) | — |
| **RQ2** | Shield effect (120 runs each) | — | See RQ1.1 | PASS 4.2%, ARR 7.5%, COLL 75.8%, falls 9, contact 17.75→24.10 s, stuck 43.0→63.7 s |
| **RQ3** | G1 camera, Alpamayo pure (60 runs/preset) | Normal reference: **70.0%** (42/60) | Normal **8.3%** (5/60); Tilted up **6.7%** (4/60); D455 **8.3%** (5/60); Benchmark **43.3%** (26/60) | — |
| **RQ4** | Arrival radius 0.6 → 5.0 m (120 runs each) | PASS 76.7→77.5%, ARR 82.5→83.3%, OSR 85.0→85.8% | PASS 6.7→13.3%, ARR 12.5→27.5%, OSR 12.5→53.3% | PASS 4.2→13.3%, ARR 7.5→23.3%, OSR 8.3→37.5% |

**Headline finding:** In mapped indoor environments, the modular ROS 2 Nav2 stack is
substantially safer, more reliable, faster, and cheaper than zero-shot Alpamayo2-Edge.
A stop-only reactive LiDAR shield degrades VLA navigation without replanning/policy feedback,
and relaxed oracles (larger arrival radii, OSR) can hide severe physical collisions.

---

## Quickstart

### 1. Reproduce the Paper Tables in ~5 Seconds (No Dependencies)

`scripts/verify_paper_tables.py` uses only the Python 3 standard library (`csv`, `json`,
`statistics`, `pathlib`). No `pip install` is required.

```bash
python3 scripts/verify_paper_tables.py
```

It reads the exact 540-run analysis dataset under `data/paper_540/`, recomputes RQ1 (overall,
by robot, by simulator, cross-simulator agreement), RQ2 (shield), RQ3 (camera ablation), and
RQ4 (oracle-threshold sweep), and asserts them against the published paper tables. Exit status
is `0` when every recomputable value matches. See `data/DATA_DICTIONARY.md` for all 49 columns,
the exact CSV curation recipe, and the two telemetry-only metrics (`Falls`, `OSR`) that cannot
be reconstructed from `runs.csv`.

Supported Python: 3.8+ (tested with Python 3.10/3.12).

### 2. Full Closed-Loop Simulation Reproduction via Docker Compose

The packaged `docker/` definitions rebuild the full evaluation stack (ROS 2 Humble + Nav2,
MuJoCo, NVIDIA Isaac Sim 4.5, and the Alpamayo2-Edge inference server). The build clones the
complete `receptionist` robot-stack source and overlays the exact study code (`scripts/`) and
frozen suites (`suites/`) from this package.

```bash
# 1) Configure host UID/GID, GPU IDs, EULA acceptance, and tokens
cp docker/.env.example docker/.env
${EDITOR:-nano} docker/.env
# Required edits:
#   HOST_UID=$(id -u), HOST_GID=$(id -g)
#   SIM_GPU / ALPAMAYO_GPU (GPU indices or UUIDs)
#   ISAAC_EULA_ACCEPTED=YES   (after accepting the NVIDIA Isaac Sim EULA)
#   HF_TOKEN=...              (read token for nvidia/Alpamayo2-Edge-Robotics)
#   GITHUB_TOKEN=...          (only if the upstream checkout is private)

# 2) Validate and build the images (first build downloads Isaac Sim / ROS / PyTorch)
docker compose -f docker/compose.yaml config --quiet
docker compose -f docker/compose.yaml build

# 3) Smoke-test Isaac Sim headless and start the Alpamayo server
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml run --rm --no-deps experiment run --stage pilot --dry-run > /tmp/rcpt-pilot-commands.txt

# 4) Run the stratified pilot (360 default-camera runs; resumable) and analyze
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```

To reproduce the complete 540-run paper campaign — 360 default-camera runs plus the 180 G1
camera-ablation runs (`tilted_up`, `alpamayo_g1_d455`, `alpamayo_benchmark`) — use the
resumable campaign driver `scripts/run_full_campaign_v2.sh` inside a `standalone` target
container (or split across two GPU containers with `container_g1` / `container_go2`), then run
`analyze`. Detailed build, GPU, standalone-container, video, and troubleshooting instructions
are in [`docker/README.md`](docker/README.md).

### 3. Suite and Scenario Specification (`S0–S4`)

The evaluation suite is frozen in `suites/` (`pilot_manifest.json`, `pilot_suite_*.json`,
`full_manifest.json`, `full_suite_*.json`, and place/destination YAML catalogs). It spans two
reconstructed buildings (`g1_mainfloor`: 28 directed routes; `hall_mu`: 42 routes). The paper
uses 6 stratified routes (3 per environment, short/medium/long, 6.9–48.4 m) crossed with 5
unmapped obstacle scenarios `S0–S4` = 30 test cases per robot and simulator.

| ID | Scenario | Configuration |
|---|---|---|
| `S0` | Clean | Nominal surveyed building with no added movable obstacles. |
| `S1` | Rotated seating | One seating obstacle (rotated bench/sofa in `g1_mainfloor` or armchair in `hall_mu`) angled 35–48° protruding into the route boundary. |
| `S2` | Chicane | Two staggered furniture obstacles on opposite sides of the path, forcing an S-curve maneuver. |
| `S3` | Low/slim profile | One perception-challenging obstacle: a low coffee table (42.6 cm high) in `g1_mainfloor` or a slim queue post in `hall_mu`. |
| `S4` | Partial blockage | Two obstacles partially blocking the nominal centerline, requiring a wider detour around the obstruction. |

| Route | Environment | Start → Goal | Length |
|---|---|---|---:|
| M1 (short) | `g1_mainfloor` (`uni_mainfloor`) | `vending_machines` → `storage_room` | 16.8 m |
| M2 (medium) | `g1_mainfloor` (`uni_mainfloor`) | `lounge` → `storage_room` | 33.4 m |
| M3 (long) | `g1_mainfloor` (`uni_mainfloor`) | `vending_machines` → `entrance` | 48.4 m |
| H1 (short) | `hall_mu` (`uni_hall`) | `bleachers` → `reception` | 6.9 m |
| H2 (medium) | `hall_mu` (`uni_hall`) | `toilets` → `rear_entry` | 18.5 m |
| H3 (long) | `hall_mu` (`uni_hall`) | `vending_machines` → `reception` | 26.7 m |

**Closed-loop protocol:** episode limit 300 s simulated time; primary arrival radius 0.60 m
(clean termination within 0.58 m or sustained stationary stop prediction); zero physical
contact and no fall required for `PASS`; 10 Hz ground-truth logging. Default cameras: G1
1.18 m / −10° / 87.2° HFOV / 320×240; Go2 ~0.38 m / 57.8° HFOV / 320×240. G1 camera presets:
`normal`, `tilted_up` (0°, 1.18 m, 90°, 640×360), `alpamayo_g1_d455` (−24.5°, 1.32 m, 90°,
640×360), and `alpamayo_benchmark` (0°, 0.88 m, 120°, 720×720).

---

## Hardware and Software Requirements

**Reference campaign host:** Ubuntu 24.04.5, AMD EPYC 7773X (48 logical CPUs), 251 GiB RAM,
2× NVIDIA RTX A6000 48 GB GPUs, Docker with ROS 2 Humble, Python 3.12, PyTorch 2.8.0, CUDA
12.8. The campaign ran at most one Alpamayo server and one Isaac Sim worker per GPU.

**For the 5-second table verification:** any machine with Python 3.8+; no GPU, network, or
third-party packages required.

**For full simulation reproduction:**

- **GPU:** NVIDIA GPU(s) with a driver compatible with CUDA 12.8 and Isaac Sim 4.5; at least
  one 48 GB-class GPU is recommended (two GPUs allow one Alpamayo server + one simulation
  worker per GPU; a single GPU works with `ISAACSIM_JOBS=1`, `ALPAMAYO_JOBS=1`).
- **Docker & NVIDIA Container Toolkit:** Docker Engine with Compose v2 and the NVIDIA Container
  Toolkit configured so `docker run --rm --gpus all ubuntu:22.04 nvidia-smi` succeeds.
- **Hugging Face token:** `HF_TOKEN` with read access to the `nvidia/Alpamayo2-Edge-Robotics`
  checkpoint (<https://huggingface.co/nvidia/Alpamayo2-Edge-Robotics>). The checkpoint is
  downloaded on first server start and cached in the `huggingface` Compose volume.
- **NVIDIA Isaac Sim EULA:** accept the NVIDIA Isaac Sim 4.5 license, then set
  `ISAAC_EULA_ACCEPTED=YES` (exports `OMNI_KIT_ACCEPT_EULA=YES`) in `docker/.env`.
- **Disk / network:** first image build downloads conda, ROS 2 Humble, PyTorch, Isaac Sim 4.5,
  and robot assets (several GB); allow generous disk space and build time.
- **Optional GitHub token:** `GITHUB_TOKEN` is only needed if the upstream `receptionist`
  checkout cloned by the Dockerfile is private.

---

## Repository Structure

```text
nav2-vs-alpamayo/
├── README.md                     # This file
├── CITATION.cff                  # CFF 1.2.0 citation metadata (edit authors)
├── LICENSE                       # MIT license (edit copyright holder)
├── .gitignore
├── data/
│   ├── DATA_DICTIONARY.md        # Column dictionary, splits, provenance, metric definitions
│   ├── CURATION_MANIFEST.json    # SHA-256, row counts, merge recipe
│   ├── paper_540/                # Exact 540-run analysis dataset (9 CSVs, 49 columns)
│   │   ├── default_camera/       #   Nav2 + Alpamayo pure/shield, G1/Go2 (360 rows)
│   │   └── camera_ablation/      #   tilted_up, d455, benchmark, G1 pure (180 rows)
│   └── source/                   # Original campaign splits + manifest/protocol/requested JSONs
├── docker/
│   ├── Dockerfile                # ROS 2 Humble / MuJoCo / Isaac Sim 4.5 / Alpamayo stack
│   ├── compose.yaml              # Two-service Compose (alpamayo + experiment)
│   ├── Dockerfile.dockerignore
│   ├── entrypoint.sh
│   ├── .env.example
│   ├── standalone.py             # Single-container pilot/full/analyze wrapper
│   └── README.md                 # Deployment, GPU, tokens, standalone, troubleshooting
├── suites/                       # Frozen S0–S4 suites, manifests, place/destination catalogs
├── scripts/
│   ├── verify_paper_tables.py    # Stdlib-only table verifier (run this first)
│   ├── run_experiment.py         # Closed-loop experiment runner
│   ├── run_full_campaign_v2.sh   # Resumable 540+ run campaign driver (container_g1/go2/all)
│   ├── generate_paper_report.py  # Paper report generator
│   ├── analyze_results.py        # Summary/pairwise analysis utilities
│   ├── build_suites.py           # Suite builder/validator
│   ├── trajectory_metrics.py     # 10 Hz trajectory metric computation
│   └── alpamayo_server.py        # Alpamayo2-Edge inference HTTP server
├── docs/                         # Project website source (GitHub Pages)
└── .github/workflows/pages.yml   # Pages deployment workflow
```

### Data curation and exact reproduction recipe

The exact dataset matching the paper is **not** `pilot_stratified_360` (which gives Nav2 81.7%,
Alpamayo 13.3%, shield 15.8%). The verified 540-run release is:

1. **Nav2 default (120 runs):** `data/source/nav2_hf_1215/{g1,go2}/runs.csv` verbatim → 76.7%
   PASS (92/120), matching Tables 3–5 and 8.
2. **Alpamayo pure + shield default (240 runs):** `data/source/campaign_v2/{g1,go2}/runs.csv`
   with `data/source/campaign_v2_retry22/g1/runs.csv` replacing matching execution keys
   `(simulator, robot, approach, environment, case_id, rep)`.
3. **G1 camera ablation, Alpamayo pure (180 runs):** `campaign_v2/camera_ablation/{tilted_up,
   alpamayo_g1_d455,alpamayo_benchmark}/runs.csv` merged with the corresponding
   `campaign_v2_retry22` rows by the same key, filtered to `approach=alpamayo_pure`,
   `robot=g1`; the Normal baseline is the G1 subset of default-camera Alpamayo pure.

Every source `manifest.json`, `protocol.json`, `requested_configurations.json`,
`requested_simulators.json` (plus `fidelity.json` and benchmark merge `splits/`) is preserved
under `data/source/`. See `data/DATA_DICTIONARY.md` and `data/CURATION_MANIFEST.json`.

---

## Citation

If you use this replication package, dataset, or code, please cite the paper and repository.
Edit the placeholders in `CITATION.cff` and in the BibTeX entry below before publishing.

<!-- TODO: Replace placeholder author list and PDF URL after finalizing authors/venue. -->
```bibtex
@misc{nav2_vs_alpamayo_2026,
  title        = {Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},
  author       = {{<!-- EDIT AUTHORS HERE: Last, First and Last, First -->}},
  year         = {2026},
  version      = {v1.0},
  note         = {Preprint and replication package},
  url          = {https://pablovalle.github.io/nav2-vs-alpamayo/}
}
```

Machine-readable citation metadata is in [`CITATION.cff`](CITATION.cff) (CFF 1.2.0).

## License

This replication package is released under the **MIT License** (see [`LICENSE`](LICENSE));
replace the placeholder copyright holder before publishing. Third-party components retain
their own licenses, including NVIDIA Isaac Sim (NVIDIA Software License Agreement), NVIDIA
Alpamayo2-Edge-Robotics model weights (Hugging Face model license), and ROS 2 / Nav2
(Apache-2.0).
