#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || { echo "Se requiere una estación Linux x86_64 con NVIDIA RTX." >&2; exit 1; }
conda_exe=${CONDA_EXE:-$(command -v conda || true)}
if [[ ! -x "$conda_exe" ]]; then conda_exe="$HOME/miniconda3/bin/conda"; fi
if [[ ! -x "$conda_exe" ]]; then echo "Activa Conda antes de instalar." >&2; exit 1; fi
source "$("$conda_exe" info --base)/etc/profile.d/conda.sh"
if ! conda activate receptionist-isaacsim 2>/dev/null; then
    conda create -y --name receptionist-isaacsim --override-channels -c conda-forge python=3.10 pip
    conda activate receptionist-isaacsim
fi
python -c 'import sys; assert sys.version_info[:2] == (3, 10), "Isaac Sim 4.5 requiere Python 3.10"'
python -m pip install torch==2.5.1 torchvision==0.20.1 --index-url https://download.pytorch.org/whl/cu118
python -m pip install 'isaacsim[all,extscache]==4.5.0' --extra-index-url https://pypi.nvidia.com \
    'numpy<2' pillow requests

if ! conda activate receptionist-isaacsim-ros 2>/dev/null; then
    conda env create --file "$here/ros-environment.yml"
    conda activate receptionist-isaacsim-ros
fi
python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torch==2.7.1'
