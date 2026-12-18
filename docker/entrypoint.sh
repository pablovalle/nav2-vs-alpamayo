#!/usr/bin/env bash
set -eo pipefail

export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-/opt/receptionist/deploy/nav2_vs_alpamayo/fastdds_udp.xml}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

source "$CONDA_ROOT/etc/profile.d/conda.sh"
conda activate receptionist-isaacsim

if [[ $# -eq 0 ]]; then
    set -- run --stage pilot --jobs auto
fi

case "$1" in
    run)
        shift
        # Fail fast if Isaac Sim is selected (or implied by default simulators)
        # and the NVIDIA EULA has not been explicitly accepted.
        dry_run=0
        help_requested=0
        sims_seen=0
        sims_has_isaac=0
        sims_current=0
        for arg in "$@"; do
            if [[ $sims_current -eq 1 ]]; then
                if [[ "$arg" == -* ]]; then
                    sims_current=0
                else
                    if [[ "$arg" == "isaacsim" ]]; then
                        sims_has_isaac=1
                    fi
                    continue
                fi
            fi
            case "$arg" in
                --dry-run)
                    dry_run=1
                    ;;
                -h|--help)
                    help_requested=1
                    ;;
                --simulators)
                    sims_seen=1
                    sims_current=1
                    sims_has_isaac=0
                    ;;
                --simulators=*)
                    sims_seen=1
                    sims_current=0
                    sims_value="${arg#--simulators=}"
                    if [[ "$sims_value" == "isaacsim" || ",$sims_value," == *",isaacsim,"* ]]; then
                        sims_has_isaac=1
                    else
                        sims_has_isaac=0
                    fi
                    ;;
            esac
        done
        if [[ $help_requested -eq 0 && $dry_run -eq 0 ]]; then
            if [[ $sims_seen -eq 0 || $sims_has_isaac -eq 1 ]]; then
                if [[ "${ISAAC_EULA_ACCEPTED:-}" != YES ]]; then
                    printf '%s\n' \
                        'ERROR: Isaac Sim is requested (default simulators include isaacsim), but ISAAC_EULA_ACCEPTED is not YES.' \
                        'Accept the NVIDIA Isaac Sim EULA and set ISAAC_EULA_ACCEPTED=YES in docker/.env or pass -e ISAAC_EULA_ACCEPTED=YES.' >&2
                    exit 2
                fi
            fi
        fi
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
