# syntax=docker/dockerfile:1
# Self-contained build: all study runtime sources are vendored in ./workspace/
# at the repository root (build context: ..). No private repositories or
# GitHub tokens are required.

FROM ubuntu:22.04 AS common
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG MINIFORGE_VERSION=25.3.0-3
ENV CONDA_ROOT=/opt/conda PYTHONUNBUFFERED=1 PYTHONNOUSERSITE=1
ENV PATH=/opt/conda/bin:${PATH}
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates curl git libgomp1 && rm -rf /var/lib/apt/lists/*
RUN curl --fail --silent --show-error --location \
    "https://github.com/conda-forge/miniforge/releases/download/${MINIFORGE_VERSION}/Miniforge3-${MINIFORGE_VERSION}-Linux-x86_64.sh" \
    -o /tmp/miniforge.sh && bash /tmp/miniforge.sh -b -p "$CONDA_ROOT" && rm /tmp/miniforge.sh

ARG HOST_UID=1000
ARG HOST_GID=1000
RUN if [[ "$HOST_UID" -ne 0 ]]; then \
        getent group "$HOST_GID" >/dev/null || groupadd --gid "$HOST_GID" experiment; \
        useradd --uid "$HOST_UID" --gid "$HOST_GID" --create-home --shell /bin/bash experiment; \
    fi && \
    install -d -o "$HOST_UID" -g "$HOST_GID" /results \
    /home/experiment/.cache /home/experiment/.cache/huggingface \
    /home/experiment/.nv/ComputeCache /home/experiment/.local/share/ov && \
    chown -R "$HOST_UID:$HOST_GID" /home/experiment
WORKDIR /opt/receptionist

FROM common AS alpamayo_environment
ARG ALPAMAYO_REVISION=43ad0a2734b3ffdf848ef3bb41ceb26019d3aaf8
RUN conda create -y -n alpamayo --override-channels -c conda-forge python=3.12 pip && \
    /opt/conda/envs/alpamayo/bin/python -m pip install --no-cache-dir \
    --index-url https://download.pytorch.org/whl/cu128 torch==2.8.0 torchvision==0.23.0 && \
    /opt/conda/envs/alpamayo/bin/python -m pip install --no-cache-dir \
    "git+https://github.com/NVlabs/alpamayo2-edge-robotics.git@${ALPAMAYO_REVISION}" && conda clean -afy
FROM alpamayo_environment AS alpamayo
COPY workspace/scripts/alpamayo_server.py scripts/
ENV HOME=/home/experiment HF_HOME=/home/experiment/.cache/huggingface \
    HF_HUB_DISABLE_XET=1 TQDM_POSITION=-1
USER ${HOST_UID}:${HOST_GID}
ENTRYPOINT ["/opt/conda/envs/alpamayo/bin/python", "scripts/alpamayo_server.py"]
CMD ["--host", "0.0.0.0", "--port", "8090", "--device", "cuda", "--embodiment", "indoor"]

FROM common AS experiment
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ffmpeg tmux libvulkan1 vulkan-tools libgl1 libglu1-mesa libegl1 libglx0 libglfw3 libgl1-mesa-dri libosmesa6 \
    libx11-6 libxext6 libxi6 libxkbcommon0 libxrender1 libxrandr2 libxcb-xinerama0 \
    libglib2.0-0 libpulse0 libasound2 libsm6 libxt6 \
    && rm -rf /var/lib/apt/lists/*

# A single ROS overlay serves both simulators. Isaac's renderer retains its own Python ABI.
RUN conda create -y -n receptionist-mujoco --override-channels --strict-channel-priority \
    -c conda-forge -c robostack-humble python=3.12 'cmake<4' 'ceres-solver=*=cpugpl*' \
    ros-humble-ros-base ros-humble-nav2-bringup ros-humble-nav2-amcl \
    ros-humble-nav2-collision-monitor ros-humble-slam-toolbox ros-humble-rosbag2-py \
    ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime \
    colcon-common-extensions compilers make pip numpy scipy pyyaml psutil pillow requests libgl libegl glfw \
    && conda clean -afy
RUN /opt/conda/envs/receptionist-mujoco/bin/python -m pip install --no-cache-dir \
    --index-url https://download.pytorch.org/whl/cpu torch==2.7.1 && \
    /opt/conda/envs/receptionist-mujoco/bin/python -m pip install --no-cache-dir mujoco==3.3.7

RUN conda create -y -n receptionist-isaacsim --override-channels -c conda-forge python=3.10 pip && \
    /opt/conda/envs/receptionist-isaacsim/bin/python -m pip install --no-cache-dir \
    --index-url https://download.pytorch.org/whl/cu118 torch==2.5.1 torchvision==0.20.1 && \
    /opt/conda/envs/receptionist-isaacsim/bin/python -m pip install --no-cache-dir \
    'isaacsim[all,extscache]==4.5.0' --extra-index-url https://pypi.nvidia.com \
    'numpy==1.26.4' 'scipy==1.15.3' pillow requests pyyaml && \
    install -d -o "$HOST_UID" -g "$HOST_GID" \
    /opt/conda/envs/receptionist-isaacsim/lib/python3.10/site-packages/omni/cache \
    /opt/conda/envs/receptionist-isaacsim/lib/python3.10/site-packages/omni/logs \
    /opt/conda/envs/receptionist-isaacsim/lib/python3.10/site-packages/omni/data && conda clean -afy

COPY workspace/receptionist_mujoco/scripts/fetch_g1.sh receptionist_mujoco/scripts/
RUN bash receptionist_mujoco/scripts/fetch_g1.sh && \
    rm -rf receptionist_mujoco/assets/unitree_rl_gym/.git && chmod a+rx receptionist_mujoco/assets/unitree_rl_gym
COPY workspace/receptionist_IsaacSim/rcpt_isaacsim/ receptionist_IsaacSim/rcpt_isaacsim/
RUN PYTHONPATH=/opt/receptionist/receptionist_IsaacSim /opt/conda/envs/receptionist-isaacsim/bin/python \
    -c 'from rcpt_isaacsim.go2 import assets; assets()' && chmod -R a+rX receptionist_IsaacSim/assets/go2

COPY workspace/src/ src/
COPY workspace/receptionist_mujoco/src/ receptionist_mujoco/src/
RUN source "$CONDA_ROOT/etc/profile.d/conda.sh" && conda activate receptionist-mujoco && \
    colcon --log-base /tmp/rcpt-colcon-log build --base-paths src receptionist_mujoco/src \
        --build-base /tmp/rcpt-colcon-build --install-base /opt/rcpt-ros \
    && rm -rf /tmp/rcpt-colcon-build /tmp/rcpt-colcon-log

# High-fidelity Nav2 localization stack: publicly pinned sources built into
# separate colcon overlays chained from /opt/rcpt-ros/local_setup.bash.
COPY workspace/eval/ eval/
COPY docker/patches/pcl_conversions.h /tmp/pcl_conversions.h
COPY docker/patches/apply_point_lio_fixes.py /tmp/apply_point_lio_fixes.py
RUN set -e; \
    export GIT_TERMINAL_PROMPT=0; \
    source "$CONDA_ROOT/etc/profile.d/conda.sh"; \
    conda activate receptionist-mujoco; \
    P="$CONDA_PREFIX"; \
    HF=/opt/rcpt-nav2-hf; \
    mkdir -p "$HF/src" "$HF/build" "$HF/scan" "$HF/vendor" "$HF/rko"; \
    export CMAKE_POLICY_VERSION_MINIMUM=3.5 CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4; \
    clone_pin() { git clone "$1" "$2"; git -C "$2" checkout --detach "$3"; }; \
    clone_pin https://github.com/ros-perception/pointcloud_to_laserscan.git "$HF/src/pointcloud_to_laserscan" 59bf996fb3ee7db0026a5cd3ce0d2a39d2e602ea; \
    colcon --log-base /tmp/colcon-scan-log build --base-paths "$HF/src/pointcloud_to_laserscan" \
        --build-base /tmp/colcon-scan-build --install-base "$HF/scan" \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_INSTALL_RPATH="$P/lib"; \
    clone_pin https://github.com/PRBonn/rko_lio.git "$HF/src/rko" 4b46678ecc0fcbd7d651faa833c064e8d27c9c4e; \
    clone_pin https://github.com/strasdat/Sophus.git "$HF/src/Sophus" de0f8d3d92bf776271e16de56d1803940ebccab9; \
    clone_pin https://github.com/Tessil/robin-map.git "$HF/src/robin-map" 4ec1bf19c6a96125ea22062f38c2cf5b958e448e; \
    clone_pin https://github.com/ros-perception/point_cloud_transport.git "$HF/src/point_cloud_transport" d635228ddfecd23cea71be0d52281a49674ad15b; \
    clone_pin https://github.com/ros-perception/point_cloud_transport_plugins.git "$HF/src/plugins" dacf624f33f0aae808004d219a110885b10fb7c6; \
    for mod in Sophus robin-map; do \
        cmake -S "$HF/src/$mod" -B "$HF/build/$mod" -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_INSTALL_PREFIX="$HF/vendor" -DBUILD_SOPHUS_TESTS=OFF \
            -DBUILD_SOPHUS_EXAMPLES=OFF -DSOPHUS_USE_BASIC_LOGGING=ON; \
        cmake --install "$HF/build/$mod"; \
    done; \
    export CMAKE_PREFIX_PATH="$HF/vendor:$P"; \
    colcon --log-base /tmp/colcon-rko-log build \
        --base-paths "$HF/src/rko" "$HF/src/point_cloud_transport/point_cloud_transport" "$HF/src/plugins/point_cloud_interfaces" \
        --build-base /tmp/colcon-rko-build --install-base "$HF/rko" --executor sequential \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
            -DCMAKE_INSTALL_RPATH="$P/lib" \
            -DCMAKE_AR="$P/bin/x86_64-conda-linux-gnu-ar" \
            -DCMAKE_RANLIB="$P/bin/x86_64-conda-linux-gnu-ranlib"; \
    rm -rf /tmp/colcon-scan-build /tmp/colcon-scan-log /tmp/colcon-rko-build /tmp/colcon-rko-log

# Point-LIO (Go2): pinned public commit + repo patch + conda-forge PCL 1.15.1.
RUN set -e; \
    source "$CONDA_ROOT/etc/profile.d/conda.sh"; \
    conda activate receptionist-mujoco; \
    P="$CONDA_PREFIX"; \
    HF=/opt/rcpt-nav2-hf; \
    cd "$HF"; \
    curl --fail -LsS --retry 3 \
        https://conda.anaconda.org/conda-forge/linux-64/pcl-1.15.1-h7d402a5_8.conda \
        -o pcl.conda; \
    echo "3d1536d780844be6e8f4bee3601ce7397a5223edd2109284845f7f363716ca31  pcl.conda" | sha256sum -c -; \
    /opt/conda/bin/python -c 'from conda_package_handling.api import extract; extract("/opt/rcpt-nav2-hf/pcl.conda", dest_dir="/opt/rcpt-nav2-hf/pcl")'; \
    rm -f pcl.conda; \
    export CMAKE_POLICY_VERSION_MINIMUM=3.5 CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3; \
    cd /opt/receptionist; \
    bash eval/fidelity/point_lio/build_point_lio.sh --workspace "$HF/plio" \
        --mode conda --pcl-prefix "$HF/pcl" \
        --pcl-conversions-header /tmp/pcl_conversions.h --jobs 2 --keep-build || \
        test -f "$HF/plio/src/point_lio/src/laserMapping.cpp"; \
    test -f "$HF/plio/src/point_lio/include/pcl_conversions/pcl_conversions.h"

# Rebuild patched Point-LIO with PCL 1.15 include/link fixes and PCD export disabled.
RUN set -e; \
    source "$CONDA_ROOT/etc/profile.d/conda.sh"; \
    conda activate receptionist-mujoco; \
    P="$CONDA_PREFIX"; \
    HF=/opt/rcpt-nav2-hf; \
    /opt/conda/bin/python /tmp/apply_point_lio_fixes.py "$HF"; \
    source "$P/setup.bash"; \
    export CMAKE_POLICY_VERSION_MINIMUM=3.5 CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3; \
    export LD_LIBRARY_PATH="$P/lib:$HF/pcl/lib:${LD_LIBRARY_PATH:-}"; \
    cd "$HF/plio"; \
    colcon --log-base log build --base-paths src --build-base "$HF/plio/build" \
        --install-base "$HF/plio/install" --parallel-workers 2 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
            "-DCMAKE_INSTALL_RPATH=$HF/pcl/lib;$P/lib" \
            -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON -DCMAKE_CXX_STANDARD=17 \
            -DCMAKE_PREFIX_PATH="$HF/pcl;$P"; \
    install -m 644 src/point_lio/LICENSE install/point_lio/share/point_lio/LICENSE; \
    rm -rf "$HF/src" "$HF/build" "$HF/plio/build" "$HF/plio/src" "$HF/plio/log" /tmp/pcl_conversions.h /tmp/apply_point_lio_fixes.py

RUN printf '\n# High-fidelity Nav2 external overlays (RKO-LIO, Point-LIO, pointcloud_to_laserscan)\nsource /opt/rcpt-nav2-hf/scan/local_setup.bash\nsource /opt/rcpt-nav2-hf/rko/local_setup.bash\nsource /opt/rcpt-nav2-hf/plio/install/local_setup.bash\n' \
    >> /opt/rcpt-ros/local_setup.bash

COPY workspace/receptionist_IsaacSim/ receptionist_IsaacSim/
COPY workspace/environments/hall_mu/ environments/hall_mu/
COPY workspace/experiments/nondeterminism_pilot/ experiments/nondeterminism_pilot/
COPY workspace/experiments/nav2_vs_alpamayo/ experiments/nav2_vs_alpamayo/
COPY workspace/experiments/test_generator/ experiments/test_generator/
RUN /opt/conda/envs/receptionist-isaacsim/bin/python -m experiments.nav2_vs_alpamayo.build_suites && \
    chown -R "$HOST_UID:$HOST_GID" experiments/nav2_vs_alpamayo/suites

COPY --chmod=755 workspace/deploy/nav2_vs_alpamayo/entrypoint.sh /opt/entrypoint.sh
COPY workspace/deploy/nav2_vs_alpamayo/fastdds_udp.xml deploy/nav2_vs_alpamayo/fastdds_udp.xml
RUN chmod -R a+rX /opt/receptionist /opt/rcpt-ros /opt/rcpt-nav2-hf
ENV HOME=/home/experiment RCPT_RESULTS_ROOT=/results RCPT_ALPAMAYO_URL=http://alpamayo:8090 \
    FASTRTPS_DEFAULT_PROFILES_FILE=/opt/receptionist/deploy/nav2_vs_alpamayo/fastdds_udp.xml \
    ROS_LOCALHOST_ONLY=0 \
    LD_LIBRARY_PATH=/opt/rcpt-nav2-hf/pcl/lib:/opt/rcpt-ros/lib
USER ${HOST_UID}:${HOST_GID}
ENTRYPOINT ["/bin/bash", "/opt/entrypoint.sh"]
CMD ["run", "--stage", "pilot", "--jobs", "auto"]

FROM experiment AS standalone
COPY --from=alpamayo_environment /opt/conda/envs/alpamayo/ /opt/conda/envs/alpamayo/
COPY workspace/scripts/alpamayo_server.py scripts/
COPY --chmod=755 workspace/deploy/nav2_vs_alpamayo/standalone.py /usr/local/bin/receptionist
ENV RCPT_RESULTS_ROOT=/workspace/results \
    HOME=/workspace/home XDG_CACHE_HOME=/workspace/cache \
    HF_HOME=/workspace/cache/huggingface HF_HUB_DISABLE_XET=1 TQDM_POSITION=-1 \
    RCPT_ALPAMAYO_URL=http://127.0.0.1:8090 \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics
USER root
# Prepare independent workspaces in each container, including the shader cache.
RUN chmod -R a+rX /opt/receptionist/scripts && \
    install -d -o "$HOST_UID" -g "$HOST_GID" /workspace /workspace/home \
    /workspace/cache /workspace/cache/huggingface /workspace/cache/nvidia /workspace/results
USER ${HOST_UID}:${HOST_GID}
WORKDIR /workspace
ENTRYPOINT ["/usr/bin/env"]
CMD ["bash"]
