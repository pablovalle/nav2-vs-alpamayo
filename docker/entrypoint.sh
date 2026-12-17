#!/usr/bin/env bash
set -eo pipefail

source "$CONDA_ROOT/etc/profile.d/conda.sh"
conda activate receptionist-isaacsim

if [[ $# -eq 0 ]]; then
    set -- run --stage pilot --jobs auto
fi

case "$1" in
    run)
        shift
        if [[ "${ISAAC_EULA_ACCEPTED:-}" == YES ]]; then
            export OMNI_KIT_ACCEPT_EULA=YES
        fi
        exec python -m experiments.nav2_vs_alpamayo.run_experiment \
            --conda-root "$CONDA_ROOT" --mujoco-install /opt/rcpt-ros \
            --isaacsim-install /opt/rcpt-ros --isaacsim-env receptionist-mujoco \
            --alpamayo-url "$RCPT_ALPAMAYO_URL" --output-dir "$RCPT_RESULTS_ROOT" "$@"
        ;;
    analyze)
        shift
        exec python -m experiments.nav2_vs_alpamayo.analyze_results \
            --output-dir "$RCPT_RESULTS_ROOT" "$@"
        ;;
    check-isaac)
        if [[ "${ISAAC_EULA_ACCEPTED:-}" != YES ]]; then
            printf '%s\n' 'Configura ISAAC_EULA_ACCEPTED=YES tras aceptar la licencia de NVIDIA.' >&2
            exit 2
        fi
        export OMNI_KIT_ACCEPT_EULA=YES
        nvidia-smi --query-gpu=index,name,memory.total,driver_version --format=csv
        exec python -c "from isaacsim import SimulationApp; app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting', 'multi_gpu': False}); app.update(); app.close(); print('Isaac Sim headless OK')"
        ;;
    *)
        exec "$@"
        ;;
esac
