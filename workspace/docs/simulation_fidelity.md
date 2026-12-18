# Simulation Fidelity

## 1. Overview

This subsystem provides two perception and localization configurations, **Low Fidelity** and **High Fidelity**, for the Unitree G1 and Go2 robots in MuJoCo and NVIDIA Isaac Sim.

The objective is to investigate how perception and localization affect autonomous robot navigation and, ultimately, how simulation-based testing results relate to physical robot executions.

In this work, simulation fidelity specifically refers to the perception and localization pipeline. It does not represent the overall physical accuracy of the simulator.

Two configurations are available:

- **Low Fidelity:** uses idealized sensor measurements and simulator ground-truth state for navigation. It provides a baseline with negligible perception and localization error.
- **High Fidelity:** uses simulated LiDAR and IMU measurements, sensor error models, and robot-specific localization pipelines to estimate the robot's state.

Both configurations preserve the same environment geometry, navigation tasks, locomotion policies and evaluation oracles within each robot and simulator. This allows differences in navigation performance to be studied without simultaneously changing the robot's locomotion architecture.

## 2. System Architecture

### 2.1. Robot-specific configurations

The two robots use different localization architectures because their physical reference systems are different.

**Unitree G1**

| Component | Low Fidelity | High Fidelity | Physical reference |
|---|---|---|---|
| LiDAR | Ideal MID-360 | Simulated MID-360 | MID-360 |
| IMU | Logged, unused | Simulated base IMU | Integrated LiDAR IMU |
| Odometry | Ground truth | RKO-LIO | RKO-LIO |
| Localization | Ideal pose | SLAM Toolbox | SLAM Toolbox |
| Navigation | Nav2 | Nav2 | Nav2 |
| Locomotion | Unitree RL Gym policy | Unitree RL Gym policy | LocoClient |

**Unitree Go2**

| Component | Low Fidelity | High Fidelity | Physical reference |
|---|---|---|---|
| LiDAR | Ideal L1 | Simulated L1 | Unitree L1 |
| IMU | Logged, unused | Simulated base IMU | Go2 body IMU |
| Odometry | Ground truth | Point-LIO | Point-LIO (planned) |
| Localization | Ideal pose | AMCL | AMCL (planned) |
| Navigation | Nav2 | Nav2 | Nav2 |
| Locomotion | Walk policy | Walk policy | SportClient |

The Go2 physical architecture is the intended target for Point-LIO validation. Its implementation has been tested offline using real sensor recordings, but live physical validation is still pending. Unitree's proprietary odometry remains available as a physical fallback.

### 2.2. Low Fidelity

Low Fidelity provides an idealized perception and localization baseline.

It retains the simulated LiDAR ray geometry, finite sensor range and robot self-occlusion, but does not introduce additional measurement noise, random dropouts or transport delays.

Simulator ground truth supplies the robot pose, odometry and scan leveling. The simulated IMU is recorded but does not contribute to navigation.

The navigation pipeline remains active: Nav2, the Collision Monitor and the original robot locomotion policy are still used.

This configuration therefore represents idealized state estimation, not a simplified animation or direct teleportation to navigation goals.

### 2.3. High Fidelity

High Fidelity replaces idealized state estimation with sensor-based estimation.

The simulated LiDAR and IMU measurements include configurable sensor imperfections. Their outputs feed the corresponding odometry and localization algorithms.

The resulting architecture is:

- **G1:** RKO-LIO → SLAM Toolbox → Nav2.
- **Go2:** Point-LIO → AMCL → Nav2.

Both systems use previously constructed maps or localization references rather than rebuilding the environment for every evaluation route. The fixed resources are [University pose graphs](../src/rcpt_bringup/maps/university_localization/) and [Hall MU localization maps](../src/rcpt_bringup/maps/hall_mu_localization/), shared between simulators.

The localization pipeline must obtain fresh sensor data, valid transforms and a valid estimated pose before navigation starts. Loss of localization prevents continued motion rather than triggering a fallback to simulator ground truth. Initialization uses an operator-configured map pose, not a live ground-truth lookup.

Simulator ground truth is reserved for independent evaluation. It does not provide pose corrections to the High Fidelity estimators or planners. It is still used internally to generate simulated sensor measurements and the proprioceptive observations required by the original locomotion policies.

## 3. Design Decisions

The architectures were selected according to the available physical robot implementations, experimental evidence and the need to maintain comparable simulation and physical pipelines.

### 3.1. Why Ground Truth in Low Fidelity?

Ground truth provides an idealized reference without perception and localization errors.

This makes it possible to distinguish navigation problems caused by the navigation system itself from those introduced by sensor measurements and state estimation.

Low Fidelity is therefore the baseline against which High Fidelity is evaluated.

### 3.2. Why RKO-LIO and SLAM Toolbox for G1?

The G1 already uses RKO-LIO and SLAM Toolbox in its physical navigation architecture.

Keeping the same algorithms in High Fidelity avoids introducing a different localization architecture solely for simulation.

SLAM Toolbox operates in localization mode against a previously constructed pose graph. It does not build a new map for every evaluation.

### 3.3. Why Point-LIO and AMCL for Go2?

The Go2 required a separate evaluation of its LiDAR-inertial odometry pipeline.

Initial experiments using physical Unitree L1 recordings showed substantial instability and trajectory drift with RKO-LIO. These problems were particularly evident during turns and in stationary portions of the recordings. This finding applies to the evaluated captures and configurations, not to RKO-LIO in general.

Point-LIO was subsequently evaluated using the L1 point cloud together with the Go2's body IMU. This combination produced substantially more stable offline odometry in the available recordings. The L1-associated IMU showed gravity/frame inconsistencies; the captures alone do not identify their underlying calibration, firmware or driver cause.

AMCL was selected as the global localization method because it allows the robot to localize directly against an existing occupancy map, without requiring a pose graph.

This architecture is used consistently in Go2 High Fidelity and is the intended architecture for the physical Go2.

### 3.4. Why Not Unitree's Proprietary Odometry in Simulation?

Unitree provides its own odometry and localization functionality for the physical Go2.

However, we do not have an equivalent publicly available executable implementation that can be supplied with simulated sensor measurements and used under the same conditions.

Using Unitree's proprietary estimator on the physical robot while using an unrelated estimator in simulation would introduce an additional architectural difference.

Point-LIO provides an alternative open-source implementation that can be integrated into both environments using a common estimation core.

Unitree odometry is retained as a physical fallback, but it is not considered an equivalent High Fidelity simulation backend.

### 3.5. Why Use the Original Locomotion Policies?

The original locomotion policies are preserved to avoid introducing additional experimental variables.

- **G1:** the pre-trained Unitree RL Gym 12-DoF policy (`motion.pt`).
- **Go2:** the Walk locomotion policy from the Go2 integration.

The policies are used in both Low and High Fidelity simulations. The physical robots use their respective Unitree controllers.

Consequently, the simulated and physical locomotion implementations are not identical, but the perception and localization comparison does not introduce unnecessary changes to the simulated locomotion layer.

### 3.6. Scope of the Contribution

RKO-LIO, Point-LIO, SLAM Toolbox and AMCL are existing algorithms, not new estimation methods developed in this project.

The contribution consists of their integration into a common simulation fidelity framework, the implementation of configurable sensor models, the adaptation of localization pipelines, startup and failure supervision, and the integration with navigation and independent evaluation.

The Point-LIO integration uses a pinned ROS 2 port and a [compatibility patch](../eval/fidelity/point_lio/point_lio_ros2_a8e2d0d.patch). The patch includes timestamp and QoS adaptations, support for simulated XYZ-only point clouds, an outage guard and a mathematically equivalent Woodbury optimization validated through regression tests. The complete mathematical derivation is preserved in the external local archive.

## 4. Sensor Models

Both robots use configurable simulated LiDAR and IMU models. The models are implemented in the shared ROS 2 packages and selected through the central fidelity configuration.

The main modeled effects are:

| Sensor characteristic | Implementation |
|---|---|
| LiDAR geometry | Finite-range ray casting with robot self-occlusion |
| Range noise | Configurable Gaussian measurement noise |
| Dropouts | Random removal of valid returns |
| Transport delay | Acquisition timestamps and ordered delivery queues |
| IMU noise | Gyroscope and accelerometer white noise |
| IMU bias | Per-run Gaussian bias |
| Sensor timing | Configurable sampling rates and transport jitter |

Low Fidelity disables the stochastic sensor errors while retaining the geometric sensor model. High Fidelity enables the configured error models.

The main sensor configuration is centralized in:

`src/rcpt_bringup/config/fidelity.yaml`

The corresponding mathematical models are implemented in:

- `src/rcpt_common/rcpt_common/simulation_sensors.py`
- `src/rcpt_common/rcpt_common/sensor_errors.py`
- `src/rcpt_common/rcpt_common/sensor_occlusion.py`

Parameter values represent engineering and modeling choices informed by available physical recordings, inherited configurations, algorithm defaults and manufacturer documentation. They should not be interpreted as a complete physical calibration of either robot. In particular, the L1's nominal ±2 cm accuracy is not a Gaussian standard deviation.

The configuration also records robot-specific sensor mounting, extrinsics, scan geometry and estimator parameters. Robot links block rays and their returns are filtered; the bounded emitter-housing aperture is an explicit modeling approximation.

## 5. Installation and Environment

The project uses ROS 2 Humble and supports MuJoCo and NVIDIA Isaac Sim. The Docker procedure below targets Linux and requires Docker, Git LFS, Internet/registry access and sufficient disk space for the images and assets.

The main repository includes a root `Containerfile` with the ROS 2 navigation stack and the required localization dependencies, including RKO-LIO, SLAM Toolbox and the patched Point-LIO build. The older simulator-only images do not contain all High Fidelity dependencies.

### 5.1. Build the Docker image

For a new checkout:

```bash
git clone https://github.com/pablovalle/nav2-vs-alpamayo.git
cd nav2-vs-alpamayo
git lfs pull
```

From the repository root:

```bash
docker build -f Containerfile -t receptionist:fidelity .
```

Start the container:

```bash
docker run -it --name receptionist-fidelity \
  --entrypoint bash \
  -e ROS_LOCALHOST_ONLY=1 \
  -v "$PWD:/workspace" \
  -w /workspace \
  receptionist:fidelity
```

This creates a persistent headless shell. Interactive viewers require a display-enabled container with authenticated display forwarding, or an equivalent native ROS environment. Isaac Sim additionally needs NVIDIA GPU access; the command above does not configure it. Reopen this container with `docker start -ai receptionist-fidelity`.

### 5.2. Prepare the workspace

Inside the container, from `/workspace`:

```bash
source /opt/ros/humble/setup.bash
source /opt/point_lio_ws/install/setup.bash

apt-get update
apt-get install -y ffmpeg libosmesa6 libglfw3 libgl1

python3 -m pip install 'numpy<2' mujoco==3.3.7 scipy matplotlib pillow pyyaml psutil requests
python3 -m pip install torch==2.7.1 --index-url https://download.pytorch.org/whl/cpu

bash receptionist_mujoco/scripts/fetch_g1.sh receptionist_mujoco/assets/unitree_rl_gym
bash receptionist_mujoco/scripts/fetch_avatar.sh

colcon build \
  --base-paths src receptionist_mujoco/src \
  --install-base receptionist_mujoco/install

source receptionist_mujoco/install/setup.bash
export PYTHONPATH="$PWD/receptionist_IsaacSim:${PYTHONPATH:-}"
```

Run the G1 fetch command once in a clean checkout; it deliberately refuses to overwrite an existing asset directory. Its script pins Unitree RL Gym commit `276801e46c5d433564f24658bac64f254b7d2d4b`. The Go2 MuJoCo meshes and Walk policy are tracked in the repository. Isaac Go2 assets are fetched and checksum-verified by `receptionist_IsaacSim/rcpt_isaacsim/go2.py` when required.

### 5.3. Isaac Sim

Isaac Sim requires a compatible NVIDIA GPU, drivers and an isolated Python/SDK environment.

The project baseline is Isaac Sim **4.5.0 / Python 3.10**. However, the reported fidelity validation was executed using **6.0.0.1 / Python 3.12**.

On a native Linux x86-64 workstation with Conda installed, the existing baseline installer is:

```bash
bash receptionist_IsaacSim/setup.sh
```

It creates `receptionist-isaacsim` (SDK) and `receptionist-isaacsim-ros` (ROS). It does not install all High Fidelity estimators or the MuJoCo runtime in those Conda environments. Prepare those dependencies separately; the Docker image does not populate host Conda prefixes. Source the built ROS overlay before direct launches and set `RCPT_ISAAC_PYTHON` to the SDK interpreter. MR3 also requires `mujoco==3.3.7` in the SDK environment.

The two fidelity levels must use the same effective simulator version within an experiment. Results obtained with different Isaac Sim versions should not be considered directly equivalent without additional validation. NVIDIA's EULA must be accepted before execution.

### 5.4. Point-LIO dependency and HPC

The Point-LIO ROS 2 integration is pinned to commit `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7` of [dfloreaa/point_lio_ros2](https://github.com/dfloreaa/point_lio_ros2). Its Unitree ancestor is `v2.0.2` / `18ed5976d8fab2bd8a5148c26a40692bd3c0dc91` of [point_lio_unilidar](https://github.com/unitreerobotics/point_lio_unilidar). It is built through:

`eval/fidelity/point_lio/build_point_lio.sh`

The root Docker image invokes the builder with `--mode apt` and includes `libpcl-dev` and `ros-humble-pcl-conversions`. For an isolated HPC Conda ROS runtime, the equivalent build uses:

```bash
bash eval/fidelity/point_lio/build_point_lio.sh --workspace "$HOME/point_lio_ws" \
  --mode conda --pcl-prefix "$PCL_PREFIX" --pcl-conversions-header "$PCL_CONVERSIONS_HEADER"
source "$HOME/point_lio_ws/install/setup.bash"
```

Prepare these paths first: `PCL_PREFIX` must contain ABI-compatible PCL, Eigen 3.4 and FLANN 1.9.2; the validated separate prefix used Boost 1.88. `PCL_CONVERSIONS_HEADER` is the matching ROS Humble header. The builder applies the committed patch and handles missing RoboStack PCL message helpers. RKO-LIO must be **0.4.2**; fidelity validation used **SLAM Toolbox 2.6.10**. Keep HPC caches, temporary files and results on persistent storage.

**Licensing note:** [original Point-LIO](https://github.com/hku-mars/Point-LIO) is BSD-3-Clause. However, the Unitree adaptation and selected ROS 2 port contain GPL-2.0 license files despite their package metadata indicating BSD. Retain copyright notices and comply with applicable corresponding-source obligations when distributing patched code, binaries or Docker images. Keep the pinned source, patch and build instructions available. RKO-LIO is MIT; SLAM Toolbox is LGPL-2.1; Isaac Sim is subject to NVIDIA license terms.

## 6. Running Experiments

Only two explicit fidelity levels are supported:

- `--fidelity low`
- `--fidelity high`

The robot-specific localization backend is selected automatically. No additional backend flag is required for simulation experiments. Omitting `--fidelity` preserves historical behavior and should not be used for a Low/High comparison.

### 6.1. Interactive demonstrations

Run from the checkout root in a prepared ROS environment with a display. The plain headless container in Section 5.1 does not provide a viewer by itself.

MuJoCo:

```bash
bash receptionist_mujoco/scripts/run_demo.sh \
  --robot g1 --scenario university \
  --fidelity high --sensor-seed 0

bash receptionist_mujoco/scripts/run_demo.sh \
  --robot go2 --scenario hall \
  --fidelity high --sensor-seed 0
```

Isaac Sim:

```bash
bash receptionist_IsaacSim/run_demo.sh \
  --robot g1 --scenario university \
  --fidelity high --sensor-seed 0

bash receptionist_IsaacSim/run_demo.sh \
  --robot go2 --scenario hall \
  --fidelity high --sensor-seed 0
```

Replace `high` with `low` to run the corresponding baseline. Wait for the console, enter an instruction such as `Robot llévame al baño`, and close with Ctrl+D or Ctrl+C.

University and Isaac Hall demos save outputs under the corresponding simulator's `runs/live-demo-*/`. Native MuJoCo Hall sessions use `receptionist_mujoco/runs/hall-nav/`; Docker Hall sessions default to `~/Videos/hall_mu/`. Set `HALL_NAV_RUNS` to override the Hall session directory.

### 6.2. Navigation experiment runner

The common experiment runner supports both simulators and both robots. It requires prepared Conda environments named `receptionist-mujoco`, `receptionist-isaacsim-ros` and `receptionist-isaacsim`, including the High estimators and built ROS overlays. The Docker preparation alone does not satisfy those requirements. The [ROS environment specification](../receptionist_IsaacSim/ros-environment.yml) provides the ROS base; add the estimator dependencies and the MuJoCo runtime where required. Use `--conda-root`, `--mujoco-install` and `--isaacsim-install` for non-default locations.

```bash
python3 -m experiments.nav2_vs_alpamayo.run_experiment \
  --stage pilot \
  --simulators mujoco isaacsim \
  --robots g1 go2 \
  --approaches nav2 \
  --fidelity high \
  --reps 3 \
  --output-dir results/high
```

Each repetition uses sensor seed `rep - 1`. Use separate output directories for Low and High.

### 6.3. Metamorphic testing

The existing G1 metamorphic test suite can be executed in the prepared Conda runtimes using:

```bash
bash experiments/run.sh mujoco \
  --fidelity high \
  --sensor-seed 0 \
  --relations MR1 MR2 MR3 MR4 MR5 \
  --output-dir results/mujoco/high
```

Replace the selector `mujoco` with `isaac`, and use `results/isaac/high` as the output directory for Isaac Sim. This wrapper selects a G1 study, not both robots; other robot-specific studies require the shared executor's study JSON and `--config` inputs. Demos and metamorphic runners accept an explicit `--sensor-seed`.

### 6.4. Experimental outputs

Common-runner outputs appear under `<output-dir>/<stage>/`; metamorphic outputs use their explicit output directory.

They can include:

- Navigation metrics and CSV files.
- Robot trajectories and localization estimates.
- Sensor and localization metadata.
- Execution logs.
- Videos and recorded sensor data.
- Per-run configuration and provenance files.

Each execution records its effective fidelity, localization backend, sensor seed and relevant configuration metadata in files including `localization.parameters.json`, `simulation.json` and rig JSON files. `localization.csv` compares the estimated pose with independent simulator truth.

A root `fidelity.json` file identifies the fidelity level of a common-runner experiment and prevents incompatible Low and High results from being mixed. Add `--record-sensors` to that runner to retain lossless sensor bags; allow sufficient storage.

**New fidelity outputs, plots, videos, bags and temporary files should remain local and should not be committed.** Existing published experimental datasets are unaffected; using a custom output directory does not automatically make every generated file Git-ignored.

## 7. Validation and Limitations

### 7.1. Software validation

The following table summarizes previously recorded validation results for the integrated implementation.

| Validation | Result |
|---|---:|
| Fidelity and sensor regression tests | 200 passed, 1 skipped |
| Nav2 vs. Alpamayo experiment tests | 16/16 passed |
| Point-LIO clean dependency build | Passed |
| Post-integration simulator smoke tests | 5/5 passed |

The post-integration smoke tests covered:

- Go2 High in MuJoCo.
- Go2 Low in MuJoCo.
- Go2 High in Isaac Sim.
- G1 High in MuJoCo.
- G1 High in Isaac Sim.

All five completed without physical contacts. The High configurations were verified to use their intended localization backends without ground-truth localization fallback. Earlier Go2 RKO-LIO results do not validate the current Point-LIO configuration.

### 7.2. Remaining limitations

The current implementation has several limitations that must be considered when interpreting experimental results.

**Physical validation**

Go2 Point-LIO has been evaluated offline using real sensor recordings, but its live operation on the physical robot remains to be validated. Clock alignment, walking vibrations and closed-loop navigation are particularly important.

**Sensor realism**

Simulated LiDAR and IMU measurements approximate physical sensor behavior. Noise, dropout, latency, sampling rates and sensor mounting are not completely calibrated for all operating conditions. Simulation uses 10 Hz LiDAR and 100 Hz IMU; physical acquisition rates differ. Reflectivity and glass transmission are not modeled.

**LiDAR acquisition**

Simulated LiDAR scans are instantaneous. Rolling acquisition distortion and per-point timestamps are not modeled. RKO-LIO deskew is disabled; Point-LIO receives zero per-point time offsets.

**Estimator outage guard**

The Point-LIO patch clamps prediction and assumes zero velocity across timestamp gaps exceeding 0.5 s. This is an explicit modeling assumption rather than a measured motion state.

**Locomotion**

The physical G1 and Go2 use Unitree controllers, whereas simulation uses their original RL locomotion policies. Their control responses are therefore not identical. Both simulated levels retain noiseless proprioceptive inputs.

**Navigation configuration**

Some physical and simulated navigation parameters, including maps, footprints, tolerances, recovery behaviors and Collision Monitor configurations, remain different.

**Control cadence**

Wall-clock Nav2 loops can produce different decision cadences per simulated second when real-time factor changes. Identical sensor seeds do not seed AMCL's internal random generator.

**Simulator versions**

The reported Isaac Sim validation uses version 6.0.0.1, whereas the inherited project baseline is 4.5.0. Further verification is necessary if the final experiments use the older version.

**Experimental interpretation**

Passing software tests and obtaining stable localization do not establish that High Fidelity improves the transferability of simulation-based test oracles. This requires comparison with independent physical robot executions.

## 8. References

1. He, D. et al. (2023). *Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry*. Advanced Intelligent Systems, 5(7), 2200459. [Paper](https://doi.org/10.1002/aisy.202200459), [original code](https://github.com/hku-mars/Point-LIO), [Unitree adaptation](https://github.com/unitreerobotics/point_lio_unilidar), [ROS 2 port](https://github.com/dfloreaa/point_lio_ros2).

2. Malladi, M. V. R. et al. (2025; revised 2026). *A Robust Approach for LiDAR-Inertial Odometry Without Sensor-Specific Modeling*. arXiv:2509.06593. [Paper](https://arxiv.org/abs/2509.06593), [RKO-LIO code](https://github.com/PRBonn/rko_lio).

3. Macenski, S. and Jambrečić, I. (2021). *SLAM Toolbox: SLAM for the dynamic world*. Journal of Open Source Software, 6(61), 2783. [Paper](https://doi.org/10.21105/joss.02783), [code](https://github.com/SteveMacenski/slam_toolbox).

4. Fox, D. (2003). *Adapting the Sample Size in Particle Filters Through KLD-Sampling*. The International Journal of Robotics Research, 22(12), 985–1003. [Paper](https://doi.org/10.1177/0278364903022012001), [Nav2/AMCL](https://github.com/ros-navigation/navigation2).

5. Unitree Robotics. *Unitree L1 LiDAR user manual*. [Official manual](https://oss-global-cdn.unitree.com/static/f5ca3e9038d44ca29f711f90005a2185.pdf).

6. Livox. *MID-360 LiDAR technical specifications*. [Official specifications](https://www.livoxtech.com/mid-360/specs).

---

**Main implementation files**

- Fidelity configuration: `src/rcpt_bringup/config/fidelity.yaml`
- Shared fidelity resolver: `src/rcpt_common/rcpt_common/fidelity.py`
- Sensor models: `src/rcpt_common/rcpt_common/`
- Point-LIO integration: `src/rcpt_bringup/rcpt_bringup/point_lio_localization.py`
- Point-LIO build: `eval/fidelity/point_lio/build_point_lio.sh`
- G1 localization: `src/rcpt_bringup/rcpt_bringup/rko_localization.py`
- Simulation runners: `receptionist_mujoco/` and `receptionist_IsaacSim/`
