#!/usr/bin/env bash
set -eo pipefail

study_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(dirname -- "$study_dir")

usage() {
    cat <<'EOF'
Uso: bash experiments/run.sh [both|mujoco|isaac] [--rebuild] [--fidelity low|high] [--sensor-seed N] [--case ID] [--relations MR1 MR2 ...]

Por defecto se ejecutan ambos simuladores. Los filtros se aplican a los dos.
--rebuild fuerza la recompilación de ROS. Si falta el módulo del estudio, se compila automáticamente.
EOF
}

simulator=both
if [[ $# -gt 0 && "$1" != -* ]]; then
    simulator=$1
    shift
fi
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    usage
    exit 0
fi
case "$simulator" in
    both)
        # A violation in one study still allows the other simulator to run.
        mujoco_status=0
        isaac_status=0
        bash "$study_dir/run.sh" mujoco "$@" || mujoco_status=$?
        if (( mujoco_status >= 128 )); then
            exit "$mujoco_status"
        fi
        bash "$study_dir/run.sh" isaac "$@" || isaac_status=$?
        if (( isaac_status >= mujoco_status )); then
            exit "$isaac_status"
        fi
        exit "$mujoco_status"
        ;;
    mujoco|isaac) ;;
    *)
        usage >&2
        exit 2
        ;;
esac

rebuild=false
if [[ "${1:-}" == --rebuild ]]; then
    rebuild=true
    shift
fi

# Start from the requested environment even if the parent shell sourced another ROS workspace.
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
export PYTHONNOUSERSITE=1

conda_base=${RECEPTIONIST_CONDA_BASE:-"$HOME/miniconda3"}
if [[ ! -r "$conda_base/etc/profile.d/conda.sh" ]]; then
    conda_base=$(conda info --base)
fi
source "$conda_base/etc/profile.d/conda.sh"

sources=("$repo/src")
extra=()
if [[ "$simulator" == mujoco ]]; then
    conda activate receptionist-mujoco
    workspace="$repo/receptionist_mujoco"
    config="$study_dir/mujoco-g1.json"
    sources+=("$workspace/src")
    extra+=(--g1-root "$workspace/assets/unitree_rl_gym")
else
    RCPT_ISAAC_PYTHON=$(
        conda activate receptionist-isaacsim
        printf '%s
' "$CONDA_PREFIX/bin/python"
    )
    export RCPT_ISAAC_PYTHON
    conda activate receptionist-isaacsim-ros
    workspace="$repo/receptionist_IsaacSim"
    config="$workspace/validation.json"
    export PYTHONPATH="$workspace${PYTHONPATH:+:$PYTHONPATH}"
fi

cd "$workspace"
build_dir="$study_dir/.ros/$simulator"
setup="$build_dir/install/local_setup.bash"
study_is_installed() (
    [[ -r "$setup" ]] &&
        source "$setup" &&
        python -c 'from rcpt_common.metamorphic import executor' 2>/dev/null
)
if $rebuild || ! study_is_installed; then
    printf 'Compilando los paquetes de ROS para %s…\n' "$simulator"
    mkdir -p "$build_dir"
    colcon --log-base "$build_dir/log" build --build-base "$build_dir/build" \
        --install-base "$build_dir/install" --base-paths "${sources[@]}"
fi
source "$setup"
if [[ "$simulator" == isaac ]]; then
    if [[ "${OMNI_KIT_ACCEPT_EULA:-}" != YES ]]; then
        printf '%s\n' 'Licencia de NVIDIA: https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/'
        read -r -p '¿Aceptas la licencia para esta ejecución de Isaac Sim? [s/N] ' accepted
        case "$accepted" in
            s|S|si|sí|Si|Sí) export OMNI_KIT_ACCEPT_EULA=YES ;;
            *) exit 2 ;;
        esac
    fi
fi
exec python -m rcpt_common.metamorphic.executor "$study_dir/navigation.json" \
    --simulator "$simulator" --config "$config" --output-dir "$study_dir/results/$simulator" \
    "${extra[@]}" "$@"
