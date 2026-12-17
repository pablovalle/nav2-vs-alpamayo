<div align="center">
  <img src="assets/teaser.png" width="100%" alt="Closed-loop architecture of Nav2, Alpamayo, and Alpamayo + reactive LiDAR shield">
  <h1>Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?</h1>
  <p><em>Lessons from Testing a Vision-Language-Action Model for Indoor Navigation</em></p>
  <p>A 540-run closed-loop comparison of <strong>ROS 2 Nav2</strong>, zero-shot <strong>Alpamayo2-Edge-Robotics</strong>, and <strong>Alpamayo + reactive LiDAR shield</strong> across Unitree G1 &amp; Go2 in MuJoCo and NVIDIA Isaac Sim. Under default cameras, Nav2 reaches <strong>76.7% PASS</strong> versus <strong>6.7%</strong> for zero-shot Alpamayo across 540 runs.</p>
  <!-- EDIT HERE: replace author/affiliation placeholders and PLACEHOLDER_PAPER_PDF_URL; also update CITATION.cff and docs/site-config.js. -->
  <p>
    <strong>Authors:</strong> Your Name<sup>1</sup> &nbsp;&middot;&nbsp; Coauthor Name<sup>2</sup><br>
    <sup>1</sup>Department, University &nbsp;&middot;&nbsp; <sup>2</sup>Department, Institution
  </p>
  <p>
    <a href="https://pablovalle.github.io/nav2-vs-alpamayo/"><img src="https://img.shields.io/badge/Project_Page-Live-4F8FD1?style=flat-square" alt="Project Page"></a>
    <a href="PLACEHOLDER_PAPER_PDF_URL"><img src="https://img.shields.io/badge/Paper-Coming_Soon-B31B1B?style=flat-square" alt="Paper (Coming Soon)"></a>
    <a href="data/paper_540"><img src="https://img.shields.io/badge/Dataset-540_Runs-FFD21E?style=flat-square" alt="Dataset · 540 Runs"></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-287745?style=flat-square" alt="License · MIT"></a>
  </p>
  <p>
    <a href="#overview">Overview</a> &nbsp;&middot;&nbsp;
    <a href="#quick-start">Quick Start</a> &nbsp;&middot;&nbsp;
    <a href="#full-simulation">Full Simulation</a> &nbsp;&middot;&nbsp;
    <a href="#dataset--scenarios">Dataset &amp; Scenarios</a> &nbsp;&middot;&nbsp;
    <a href="#results">Results</a> &nbsp;&middot;&nbsp;
    <a href="#citation--license">Citation</a>
  </p>
</div>

## Overview
Four numbers tell the story, all recomputed from the 540-run dataset:

- **76.7% vs. 6.7% PASS** — Nav2 completes 92/120 default-camera runs with 0 falls; zero-shot Alpamayo completes 8/120 with 70.8% collisions and 5 falls.
- **540 closed-loop runs** — 360 default-camera runs (3 approaches × 2 robots × 2 simulators × 6 routes × 5 scenarios) plus 180 G1 camera-ablation runs.
- **8.3% → 43.3% camera jump** — matching the G1 camera to Alpamayo's benchmark setup lifts PASS from 5/60 to 26/60, still below Nav2's 70.0%.
- **70.8% → 75.8% shield regression** — a stop-only reactive LiDAR shield reduces PASS from 8 to 5 and increases falls from 5 to 9 without replanning or policy feedback.

## Quick Start
### 1. Clone & Verify All Paper Tables (5 seconds, stdlib only)
```bash
git clone https://github.com/pablovalle/nav2-vs-alpamayo.git
cd nav2-vs-alpamayo && python3 scripts/verify_paper_tables.py
```
Outputs `OK: all 333 recomputable assertions match the published paper tables.` (exit code `0`); no GPU, network, or third-party packages required.

### 2. Reproduce Simulations (Docker Compose)
```bash
cp docker/.env.example docker/.env
# Edit docker/.env: set HOST_UID/HOST_GID, SIM_GPU/ALPAMAYO_GPU, ISAAC_EULA_ACCEPTED=YES, HF_TOKEN
docker compose -f docker/compose.yaml up
```
The `experiment` service runs the 360-run stratified pilot and stores CSVs, trajectories, logs, and videos under `docker/results/`. Full GPU splits, standalone mode, and the 540-run + camera ablation campaign are documented in [`docker/README.md`](docker/README.md).

## Full Simulation
The `docker/` stack rebuilds ROS 2 Humble + Nav2, MuJoCo, NVIDIA Isaac Sim 4.5, and the Alpamayo2-Edge inference server. Requires Docker Engine + Compose v2, a CUDA 12.8-compatible NVIDIA GPU, an accepted NVIDIA Isaac Sim EULA, and a Hugging Face read token for `nvidia/Alpamayo2-Edge-Robotics`.

```bash
docker compose -f docker/compose.yaml config --quiet   # validate .env and Compose file
docker compose -f docker/compose.yaml build            # first build downloads Isaac Sim / ROS / PyTorch
docker compose -f docker/compose.yaml run --rm --no-deps experiment check-isaac
docker compose -f docker/compose.yaml up -d --wait --wait-timeout 1800 alpamayo
docker compose -f docker/compose.yaml up -d experiment
docker compose -f docker/compose.yaml logs -f experiment
docker compose -f docker/compose.yaml run --rm --no-deps experiment analyze --stage pilot
```
Pause/resume with `docker compose -f docker/compose.yaml stop experiment` and `up -d experiment`. For the complete 540-run paper campaign (including the 180 G1 camera-ablation runs), use `scripts/run_full_campaign_v2.sh` inside the `standalone` target; see [`docker/README.md`](docker/README.md) for GPU splitting, tokens, standalone commands, outputs, and troubleshooting.

## Repository Structure
```text
assets/        README teaser, environment and camera figures
data/          paper_540/ analysis CSVs (540 runs), source/ provenance, DATA_DICTIONARY.md
docker/        ROS 2 + MuJoCo + Isaac Sim + Alpamayo container stack (README.md)
docs/          GitHub Pages project website source
scripts/       verify_paper_tables.py, experiment runner, campaign driver, analysis tools
suites/        frozen routes, S0–S4 scenarios, and destination catalogs
RESULTS.md     full detailed Tables 3–8 and RQ1–RQ4 findings
```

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
@misc{nav2_vs_alpamayo_2026,
  title   = {Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},
  author  = {Your Name and Coauthor Name},
  year    = {2026},
  version = {v1.0},
  note    = {Preprint and replication package},
  url     = {https://pablovalle.github.io/nav2-vs-alpamayo/}
}
```
Add authors and the paper URL in this file's hero block, [`CITATION.cff`](CITATION.cff), and [`docs/site-config.js`](docs/site-config.js) before publishing. Released under the **MIT License** (see [`LICENSE`](LICENSE)); third-party components retain their own licenses.
