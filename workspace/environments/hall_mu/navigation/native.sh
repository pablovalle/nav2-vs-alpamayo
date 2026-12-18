#!/usr/bin/env bash
set -eo pipefail

HERE=$(cd -- "$(dirname -- "$0")" && pwd -P)
REPO=$(cd "$HERE/../../.." && pwd -P)
ACTION=$1 REBUILD=$2 AUTO_VIDEO=$3
shift 3
if ! command -v ros2 >/dev/null; then
    conda_exe=${CONDA_EXE:-$(command -v conda || true)}
    [[ -x "$conda_exe" ]] || conda_exe="$HOME/miniconda3/bin/conda"
    if [[ ! -x "$conda_exe" ]]; then
        echo 'Activa un entorno ROS 2 Humble con Nav2 y MuJoCo, o usa --docker.' >&2
        exit 1
    fi
    source "$("$conda_exe" info --base)/etc/profile.d/conda.sh"
    conda activate "${HALL_NAV_CONDA_ENV:-receptionist-isaacsim-ros}"
fi
if ! python3 -c 'import rclpy, mujoco, torch, PIL, yaml'; then
    echo 'Instala las dependencias de receptionist_mujoco/requirements.txt en tu entorno ROS y PyTorch para las políticas.' >&2
    exit 1
fi

if [[ "$ACTION" == render ]]; then
    if [[ $# != 1 || ! -s "$1/trace/state.jsonl" ]]; then
        echo 'Uso: run.sh render --native DIRECTORIO_DE_LA_SESIÓN' >&2
        exit 2
    fi
    RUN=$(cd -- "$1" && pwd -P)
else
    RUN_ROOT=${HALL_NAV_RUNS:-"$REPO/receptionist_mujoco/runs/hall-nav"}
    mkdir -p "$RUN_ROOT"
    RUN=$(mktemp -d "$RUN_ROOT/session.XXXXXXXX")
fi
INSTALL=${HALL_NAV_INSTALL:-"$REPO/receptionist_mujoco/install"}
if "$REBUILD" || [[ ! -f "$INSTALL/rcpt_mujoco/share/rcpt_mujoco/package.xml" ]]; then
    colcon --log-base "$RUN/colcon" build --base-paths "$REPO/src" "$REPO/receptionist_mujoco/src" \
        --build-base "$REPO/receptionist_mujoco/build" --install-base "$INSTALL"
fi
source "$INSTALL/local_setup.bash"
export HALL_NAV_RUN="$RUN" ROS_LOG_DIR="$RUN/ros"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
export HALL_NAV_G1_ROOT=${HALL_NAV_G1_ROOT:-"$REPO/receptionist_mujoco/assets/unitree_rl_gym"}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ "$ACTION" == render ]]; then
    exec env MUJOCO_GL="${MUJOCO_GL:-egl}" python3 "$HERE/visual.py" render \
        "$RUN/trace" "$RUN/navigation.mp4" --camera rear --resolution 960 540
fi
if "$AUTO_VIDEO"; then set -- "$@" --record; fi
printf 'Session outputs: %s\n' "$RUN"
status=0
python3 "$HERE/session.py" "$ACTION" "$@" || status=$?
if "$AUTO_VIDEO" && [[ -s "$RUN/trace/state.jsonl" ]]; then
    bash "$HERE/native.sh" render false false "$RUN" || exit $?
fi
exit "$status"
