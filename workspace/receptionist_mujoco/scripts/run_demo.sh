#!/usr/bin/env bash
set -eo pipefail

workspace=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
os=$(uname -s)
robot=g1
scenario=university
fidelity=legacy
fidelity_config=
localization_map=auto
sensor_seed=0
options=()
game=()
alpamayo=()
safety_shield=()
mode=default
while [[ $# -gt 0 ]]; do
    case "$1" in
        --sensor-seed) sensor_seed=${2:?Missing sensor seed}; shift 2 ;;
        --fidelity-config) fidelity_config=${2:?Missing fidelity configuration}; shift 2 ;;
        --localization-map) localization_map=${2:?Missing localization map}; shift 2 ;;
        --fidelity)
            fidelity=${2:-}
            case "$fidelity" in legacy|low|high) ;; *) echo 'Use --fidelity low|high (or legacy for historical behaviour).' >&2; exit 2 ;; esac
            shift 2
            ;;
        --nav|--alpamayo|--game-controls|--keyboard)
            requested=${1#--}
            if [[ "$mode" != default && "$mode" != "$requested" ]]; then
                printf 'Choose one mode: --nav, --alpamayo, --game-controls or --keyboard.\n' >&2
                exit 2
            fi
            mode=$requested
            shift
            ;;
        --safety-shield)
            safety_shield=(--safety-shield)
            shift
            ;;
        --scenario)
            scenario=${2:-}
            case "$scenario" in
                university|hall) ;;
                *) printf 'Use --scenario university or --scenario hall.\n' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --robot)
            robot=${2:-}
            case "$robot" in
                g1|go2) ;;
                *) printf 'Use --robot g1 or --robot go2.\n' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        *) options+=("$1"); shift ;;
    esac
done
set -- "${options[@]}"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    printf 'Usage: bash %s [--robot g1|go2] [--scenario university|hall] [--nav|--alpamayo [--safety-shield]|--game-controls] [options]\n' "$0"
    printf 'Nav2 is the default in both scenarios (includes collision_monitor and people_tracker).\n'
    printf 'Use --alpamayo (G1 or Go2) for pure vision-only Alpamayo 2 Edge Robotics (no LiDAR safety); add --safety-shield to enable collision_monitor and people_tracker.\n'
    printf 'Fidelity: --fidelity low|high [--fidelity-config PATH] [--localization-map auto|navigation|PATH] [--sensor-seed N].\n'
    printf 'University: --docker, --rebuild\n'
    printf 'Hall: --keyboard, --docker, --validate, --fast\n'
    exit 0
fi
if [[ "$mode" == default ]]; then
    mode=nav
    if [[ "$scenario" == hall ]]; then
        for option in "$@"; do
            case "$option" in
                --validate|--fast|--output) mode=keyboard; break ;;
            esac
        done
    fi
fi
if [[ "$mode" == keyboard && "$scenario" != hall ]]; then
    printf 'Use --game-controls for manual driving in University.\n' >&2
    exit 2
fi
if [[ ${#safety_shield[@]} -gt 0 && "$mode" != alpamayo ]]; then
    printf 'Use --safety-shield only with --alpamayo (--nav already includes collision_monitor and people_tracker).\n' >&2
    exit 2
fi
if [[ "$mode" == game-controls || "$mode" == keyboard ]] && [[ "$fidelity" != legacy ]]; then
    printf 'Explicit fidelity modes require --nav; manual driving does not run localization.\n' >&2
    exit 2
fi
if [[ "$mode" == game-controls ]]; then
    game=(--game-controls)
fi
if [[ "$mode" == alpamayo ]]; then
    alpamayo=(--alpamayo)
fi
if [[ "$scenario" == hall && ( "$mode" == nav || "$mode" == alpamayo ) ]]; then
    action=view
    transport=--native
    [[ "$os" != Darwin ]] || transport=--docker
    nav_options=()
    for option in "$@"; do
        case "$option" in
            --validate) action=validate ;;
            --headless) action=headless ;;
            --docker|--native) transport=$option ;;
            *) nav_options+=("$option") ;;
        esac
    done
    exec bash "$workspace/../environments/hall_mu/navigation/run.sh" "$action" "$transport" \
        --robot "$robot" --fidelity "$fidelity" --fidelity-config "$fidelity_config" --localization-map "$localization_map" --sensor-seed "$sensor_seed" "${alpamayo[@]}" "${safety_shield[@]}" "${nav_options[@]}"
fi
if [[ "$scenario" == hall ]]; then
    exec bash "$workspace/scripts/run_hall.sh" "$robot" "${game[@]}" "$@"
fi
case "${1:-}" in
    ''|--docker|--rebuild) ;;
    *) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
esac
if [[ $# -gt 1 ]]; then
    printf 'Use at most one option. See --help.\n' >&2
    exit 2
fi

if [[ "$os" == Darwin || "${1:-}" == --docker ]]; then
    if ! command -v docker >/dev/null || ! docker info >/dev/null 2>&1; then
        printf 'Start Docker before running the browser demo (Docker Desktop on macOS).\n' >&2
        exit 1
    fi
    port=${RCPT_VIEWER_PORT:-6080}
    mkdir -p "$workspace/runs"
    docker build --target live-demo --build-context "receptionist=$workspace/../src" \
        -t receptionist-mujoco:live-demo "$workspace"
    exec docker run --rm --init -it --user "$(id -u):$(id -g)" \
        -p "127.0.0.1:$port:6080" -e "RCPT_VIEWER_PORT=$port" \
        --mount "type=bind,source=$workspace/runs,target=/runs" receptionist-mujoco:live-demo \
        xvfb-run -a -s "-screen 0 1280x720x24 -nolisten tcp" python3 \
        /opt/receptionist_mujoco/scripts/run_live_demo.py --browser --runs /runs --robot "$robot" --fidelity "$fidelity" --fidelity-config "$fidelity_config" --localization-map "$localization_map" --sensor-seed "$sensor_seed" "${game[@]}" "${alpamayo[@]}" "${safety_shield[@]}"
fi

if [[ "$os" != Linux ]]; then
    printf 'Use --docker on a host with Docker available.\n' >&2
    exit 1
fi

if [[ "${CONDA_DEFAULT_ENV:-}" != receptionist-mujoco ]]; then
    if [[ -r "${CONDA_EXE%/bin/conda}/etc/profile.d/conda.sh" ]]; then
        source "${CONDA_EXE%/bin/conda}/etc/profile.d/conda.sh"
    elif [[ -r "$HOME/miniconda3/etc/profile.d/conda.sh" ]]; then
        source "$HOME/miniconda3/etc/profile.d/conda.sh"
    fi
    if declare -F conda >/dev/null; then
        conda activate receptionist-mujoco 2>/dev/null || true
    fi
fi
if ! command -v ros2 >/dev/null && [[ -r /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
fi
if ! command -v ros2 >/dev/null; then
    printf 'Activate the ROS 2 Humble simulation environment or run with --docker.\n' >&2
    exit 1
fi

if [[ "${1:-}" == --rebuild || ! -f "$workspace/install/rcpt_bringup/share/rcpt_bringup/package.xml" ||
      ! -f "$workspace/install/rcpt_mujoco/share/rcpt_mujoco/package.xml" ||
      ( "$robot" == go2 && ! -f "$workspace/install/rcpt_mujoco/share/rcpt_mujoco/policies/go2/walk.pt" ) ]]; then
    ( cd "$workspace" && colcon build --cmake-clean-cache --base-paths ../src src )
fi
source "$workspace/install/local_setup.bash"
if [[ ${#game[@]} -gt 0 ]]; then
    export PYTHONPATH="$workspace/src/rcpt_mujoco${PYTHONPATH:+:$PYTHONPATH}"
fi

g1_root="$workspace/assets/unitree_rl_gym"
if [[ "$robot" == g1 && ! -d "$g1_root" ]]; then
    bash "$workspace/scripts/fetch_g1.sh" "$g1_root"
fi
if [[ ! -r "$workspace/assets/avatars/arjun_smart.glb" ]]; then
    bash "$workspace/scripts/fetch_avatar.sh"
fi
exec python3 "$workspace/scripts/run_live_demo.py" --runs "$workspace/runs" --robot "$robot" --fidelity "$fidelity" --fidelity-config "$fidelity_config" --localization-map "$localization_map" --sensor-seed "$sensor_seed" "${game[@]}" "${alpamayo[@]}" "${safety_shield[@]}"
