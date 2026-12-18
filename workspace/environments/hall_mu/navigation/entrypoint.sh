#!/usr/bin/env bash
set -eo pipefail
source /opt/receptionist_mujoco/install/setup.bash
export HALL_NAV_G1_ROOT=/opt/receptionist_mujoco/assets/unitree_rl_gym
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
export HOME=/tmp/hall-nav-home ROS_LOG_DIR=/data/ros
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$HOME" "$ROS_LOG_DIR"
cd /tmp
if [[ ! -f /data/install/setup.bash ]]; then
    colcon --log-base /tmp/hall-colcon-log build --base-paths /workspace/src \
        --build-base /tmp/hall-colcon-build --install-base /data/install > /data/build.log 2>&1 || {
        tail -n 50 /data/build.log; exit 1;
    }
fi
source /data/install/setup.bash
# Reuse the current shared simulator, without installing or modifying its package.
export PYTHONPATH="/workspace/receptionist_mujoco/src/rcpt_mujoco:${PYTHONPATH:-}"
for package in /workspace/src/rcpt_*; do
    name=${package##*/}
    if [[ -d "$package/$name" ]]; then export PYTHONPATH="$package:$PYTHONPATH"; fi
done
export HALL_NAV_RUN=/data
cd /workspace
exec "$@"
