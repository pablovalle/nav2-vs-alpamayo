#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)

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
    printf 'University: --light, --no-video, --quality/--path-traced, --rebuild, --validate [suite.json]\n'
    printf 'Hall: --keyboard, --demo, --mapping-02 (Go2), --validate [--capture DIR], --build\n'
    exit 0
fi
if [[ "$mode" == default ]]; then
    mode=nav
    if [[ "$scenario" == hall ]]; then
        for option in "$@"; do
            case "$option" in
                --validate|--capture|--build|--demo|--mapping-02) mode=keyboard; break ;;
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
if [[ "$scenario" == hall && "$mode" != nav && "$mode" != alpamayo ]]; then
    if [[ "${1:-}" == --build ]]; then
        exec bash "$here/run_hall_mu.sh" "$@"
    fi
    exec bash "$here/run_hall_mu.sh" --robot "$robot" "${game[@]}" "$@"
fi
case "${1:-}" in
    --light) export RCPT_ISAAC_LIGHT=1 ;;
    --no-video) ;;
    --quality|--path-traced) export RCPT_ISAAC_RENDERER=PathTracing RCPT_ISAAC_LIGHT=0 ;;
    --validate)
        if [[ "$scenario" == hall ]]; then
            echo "Con --nav, usa la consola para probar los destinos del Hall." >&2; exit 2
        fi
        if [[ ${#game[@]} -gt 0 ]]; then
            printf 'Use --game-controls with the interactive viewer.\n' >&2
            exit 2
        fi
        suite="${2:-$here/suites/mainfloor-pedestrian-crossing.json}"
        export RCPT_ISAAC_HEADLESS=1
        if [[ $# -gt 1 ]]; then shift; fi
        ;;
    --rebuild|'') ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
if [[ $(uname -s) != Linux ]]; then
    echo "Ejecuta Isaac Sim en la estación Linux con GPU RTX. Puedes manejar el escritorio de esa estación desde el Mac." >&2
    exit 1
fi
conda_exe=${CONDA_EXE:-$(command -v conda || true)}
if [[ ! -x "$conda_exe" ]]; then conda_exe="$HOME/miniconda3/bin/conda"; fi
if [[ ! -x "$conda_exe" ]]; then echo "Activa Conda antes de lanzar la demo." >&2; exit 1; fi
source "$("$conda_exe" info --base)/etc/profile.d/conda.sh"
conda activate receptionist-isaacsim
export RCPT_ISAAC_PYTHON="$CONDA_PREFIX/bin/python"
if ! "$RCPT_ISAAC_PYTHON" -m pip show isaacsim >/dev/null; then
    echo "Instala el entorno con bash receptionist_IsaacSim/setup.sh" >&2
    exit 1
fi
if [[ "${OMNI_KIT_ACCEPT_EULA:-}" != YES ]]; then
    echo "Licencia de NVIDIA: https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/"
    read -r -p "¿Aceptas la licencia para esta ejecución de Isaac Sim? [s/N] " accept
    case "$accept" in [sS]|[sS][iI]|sí|Sí) export OMNI_KIT_ACCEPT_EULA=YES ;; *) exit 1 ;; esac
fi
if ! conda activate receptionist-isaacsim-ros; then
    echo "Instala los entornos con bash $here/setup.sh" >&2
    exit 1
fi
if ! python -m pip show torch >/dev/null 2>&1; then
    echo "Instala PyTorch y ROS con bash $here/setup.sh" >&2
    exit 1
fi
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONNOUSERSITE=1
unset RCPT_ISAAC_FFMPEG
if [[ "${1:-}" != --no-video && -z "${suite:-}" ]]; then
    if ! RCPT_ISAAC_FFMPEG=$(command -v ffmpeg); then
        echo "Para grabar instala FFmpeg o ejecuta la demo con --no-video." >&2
        exit 1
    fi
    export RCPT_ISAAC_FFMPEG
fi
if [[ "${1:-}" == --rebuild || ! -f "$here/install/rcpt_bringup/share/rcpt_bringup/package.xml" ]]; then
    (cd "$here" && colcon build --cmake-clean-cache --base-paths ../src)
fi
source "$here/install/local_setup.bash"
if [[ "$scenario" == university && ! -r "$here/assets/avatars/arjun_smart.glb" ]]; then
    python -m rcpt_isaacsim.avatars --directory "$here/assets/avatars"
fi
if [[ -n "${suite:-}" ]]; then
    exec python -m rcpt_isaacsim.suite_runner "$suite" --robot "$robot" --fidelity "$fidelity" --sensor-seed "$sensor_seed" ${fidelity_config:+--fidelity-config "$fidelity_config"}
fi
exec python "$here/run_live_demo.py" --runs "$here/runs" --robot "$robot" --scenario "$scenario" --fidelity "$fidelity" --fidelity-config "$fidelity_config" --localization-map "$localization_map" --sensor-seed "$sensor_seed" "${game[@]}" "${alpamayo[@]}" "${safety_shield[@]}"
