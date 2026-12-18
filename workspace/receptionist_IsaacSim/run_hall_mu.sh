#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    printf 'Usage: bash %s [--robot g1|go2] [--game-controls | --demo | --mapping-02 [--validate] | --validate [--capture OUTPUT_DIR] | --build]\n' "$0"
    exit 0
fi
if [[ $(uname -s) != Linux ]]; then
    printf 'Isaac Sim requiere la estación Linux con GPU RTX.\n' >&2
    exit 1
fi
conda_exe=${CONDA_EXE:-$(command -v conda || true)}
if [[ ! -x "$conda_exe" ]]; then conda_exe="$HOME/miniconda3/bin/conda"; fi
if [[ ! -x "$conda_exe" ]]; then
    printf 'Instala el entorno con bash %s/setup.sh\n' "$here" >&2
    exit 1
fi
source "$("$conda_exe" info --base)/etc/profile.d/conda.sh"
conda activate receptionist-isaacsim
if [[ "${1:-}" == --build ]]; then
    usd_libs=("$CONDA_PREFIX"/lib/python3.10/site-packages/isaacsim/extscache/omni.usd.libs-*/)
    export PYTHONPATH="${usd_libs[0]}${PYTHONPATH:+:$PYTHONPATH}"
    export LD_LIBRARY_PATH="${usd_libs[0]}bin:$CONDA_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    exec python "$here/hall_mu/build_scene.py"
fi
if [[ "${OMNI_KIT_ACCEPT_EULA:-}" != YES ]]; then
    printf 'Licencia de NVIDIA: https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/\n'
    read -r -p '¿Aceptas la licencia para esta ejecución de Isaac Sim? [s/N] ' accept
    case "$accept" in [sS]|[sS][iI]|sí|Sí) export OMNI_KIT_ACCEPT_EULA=YES ;; *) exit 1 ;; esac
fi
exec python "$here/hall_mu/run.py" "$@"
