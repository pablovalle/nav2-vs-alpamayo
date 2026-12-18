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
    ros-humble-ros-base ros-humble-nav2-bringup ros-humble-nav2-collision-monitor \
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

COPY workspace/receptionist_IsaacSim/ receptionist_IsaacSim/
COPY workspace/environments/hall_mu/ environments/hall_mu/
COPY workspace/experiments/nondeterminism_pilot/ experiments/nondeterminism_pilot/
COPY workspace/experiments/nav2_vs_alpamayo/ experiments/nav2_vs_alpamayo/
COPY workspace/experiments/test_generator/ experiments/test_generator/
RUN /opt/conda/envs/receptionist-isaacsim/bin/python -m experiments.nav2_vs_alpamayo.build_suites && \
    chown -R "$HOST_UID:$HOST_GID" experiments/nav2_vs_alpamayo/suites

COPY workspace/deploy/nav2_vs_alpamayo/entrypoint.sh /opt/entrypoint.sh
ENV HOME=/home/experiment RCPT_RESULTS_ROOT=/results RCPT_ALPAMAYO_URL=http://alpamayo:8090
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
RUN install -d -o "$HOST_UID" -g "$HOST_GID" /workspace /workspace/home \
    /workspace/cache /workspace/cache/huggingface /workspace/cache/nvidia /workspace/results
USER ${HOST_UID}:${HOST_GID}
WORKDIR /workspace
ENTRYPOINT ["/usr/bin/env"]
CMD ["bash"]
