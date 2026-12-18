#!/usr/bin/env bash
# Existing ROS/Nav2 image, isolated DDS; no image rebuild, robot network or robot SDK.
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
IMAGE=${HALL_NAV_IMAGE:-receptionist-mujoco:live-demo}
NATIVE=false
BROWSER=false
REBUILD=false
ACTION=${1:-view}
shift || true
AUTO_VIDEO=false
if [[ "$ACTION" == view || "$ACTION" == headless ]]; then AUTO_VIDEO=true; fi
OPTIONS=()
for option in "$@"; do
    case "$option" in
        --native) NATIVE=true ;;
        --docker) NATIVE=false ;;
        --rebuild) REBUILD=true ;;
        --no-video) AUTO_VIDEO=false ;;
        --record) AUTO_VIDEO=true; OPTIONS+=("$option") ;;
        *) OPTIONS+=("$option") ;;
    esac
done
set -- "${OPTIONS[@]}"
if "$NATIVE"; then
    exec bash "$HERE/native.sh" "$ACTION" "$REBUILD" "$AUTO_VIDEO" "$@"
fi
if ! command -v docker >/dev/null || ! docker info >/dev/null 2>&1; then
    echo 'Start Docker or use --native on a Linux ROS/Nav2 installation.' >&2
    exit 1
fi
if [[ -z "${HALL_NAV_IMAGE:-}" && "$ACTION" != render ]]; then
    docker build --target live-demo --build-context "receptionist=$REPO/src" -t "$IMAGE" "$REPO/receptionist_mujoco"
fi
GPU=()
if [[ "$ACTION" == render || ( "$ACTION" == view && ${HALL_NAV_GPU:-0} == 1 ) ]]; then
    # Render nodes expose desktop graphics only; headless experiments need none.
    for device in /dev/dri/renderD*; do
        [[ -r "$device" ]] || continue
        GPU+=(--device "$device:$device:rw" --group-add "$(stat -c '%g' "$device")")
    done
fi
case "$ACTION" in
    view|headless|validate) ;;
    render)
        if [[ $# != 1 || ! -f "$1/trace/state.jsonl" ]]; then
            echo 'Usage: run.sh render SESSION_DIRECTORY (record the session with --record first)' >&2
            exit 2
        fi
        RUN=$(cd -- "$1" && pwd)
        if [[ -e "$RUN/navigation.mp4" ]]; then
            echo "Video already exists: $RUN/navigation.mp4" >&2
            exit 2
        fi
        echo "Rendering recorded physics to $RUN/navigation.mp4"
        RENDER_STARTED=$(date +%s)
        set +e
        docker run --rm --init --network none --user "$(id -u):$(id -g)" \
            "${GPU[@]}" \
            -e MUJOCO_GL=egl -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
            -e PYTHONPATH=/workspace/receptionist_mujoco/src/rcpt_mujoco:/workspace/src/rcpt_common:/workspace/src/rcpt_bringup \
            --mount "type=bind,src=$REPO,dst=/workspace,readonly" \
            --mount "type=bind,src=$RUN,dst=/data" --entrypoint python3 "$IMAGE" \
            /workspace/environments/hall_mu/navigation/visual.py render /data/trace /data/navigation.mp4 --camera rear --resolution 960 540 \
            2>&1 | tee -ai "$RUN/render.log"
        RENDER_STATUS=${PIPESTATUS[0]}
        set -e
        if [[ "$RENDER_STATUS" == 0 ]]; then
            printf 'Video saved: %s\nOpen: google-chrome %q\nRender elapsed: %s seconds\n' \
                "$RUN/navigation.mp4" "$RUN/navigation.mp4" "$(( $(date +%s)-RENDER_STARTED ))" | tee -a "$RUN/render.log"
        else
            printf 'Render failed (%s). Recorded states retained: %s/trace\nSee: %s/render.log\n' \
                "$RENDER_STATUS" "$RUN" "$RUN" >&2
        fi
        exit "$RENDER_STATUS"
        ;;
    *) echo 'Usage: run.sh view|headless|validate [--native|--docker] [--robot g1|go2] [--record|--no-video] [--lang es|en|eu] [--level coordinates|semantic|language|all] [--destination ID] [--start-pose X Y YAW_DEG] [--blocked-goal sofa_side|wc_sign_side] [--text WORDS] [--reply WORDS ...]; run.sh render SESSION_DIRECTORY' >&2; exit 2;;
esac
RUN_ROOT=${HALL_NAV_RUNS:-"$HOME/Videos/hall_mu"}
mkdir -p "$RUN_ROOT"
RUN=$(mktemp -d "$RUN_ROOT/$(date -u +%Y%m%dT%H%M%SZ).XXXXXX")
SESSION_LOG="$RUN/session.log"
printf 'Session outputs: %s\nSession log: %s\n' "$RUN" "$SESSION_LOG" | tee -a "$SESSION_LOG"
if "$AUTO_VIDEO"; then
    set -- "$@" --record
    echo 'Video recording enabled, including your instructions and robot replies. Ctrl+D closes the interaction and starts offline rendering.' | tee -a "$SESSION_LOG"
fi
EXTRA=()
if [[ "$ACTION" == view ]]; then
    if [[ $(uname -s) == Darwin || -z "${DISPLAY:-}" ]]; then
        BROWSER=true
        PORT=${RCPT_VIEWER_PORT:-6080}
        EXTRA+=(-p "127.0.0.1:$PORT:6080" -e "RCPT_VIEWER_PORT=$PORT" -e MUJOCO_GL=osmesa)
        printf 'Viewer: http://localhost:%s/vnc.html?autoconnect=1&resize=scale\n' "$PORT"
    else
        EXTRA+=("${GPU[@]}" -e DISPLAY --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly)
        if [[ -n ${XAUTHORITY:-} && -r $XAUTHORITY ]]; then
            EXTRA+=(-e "XAUTHORITY=$XAUTHORITY" --mount "type=bind,src=$XAUTHORITY,dst=$XAUTHORITY,readonly")
        fi
    fi
fi
if [[ -t 0 && -t 1 ]]; then EXTRA+=(-it); fi
# Keep the host launcher alive until the container has closed/flushed the trace.
trap ':' INT
COMMAND=(python3 /workspace/environments/hall_mu/navigation/session.py "$ACTION" "$@")
NETWORK=(--network none)
if "$BROWSER"; then
    NETWORK=()
    COMMAND=(xvfb-run -a -s '-screen 0 1280x720x24 -nolisten tcp'
             bash /opt/receptionist_mujoco/scripts/hall_browser.sh "${COMMAND[@]}")
fi
set +e
docker run --rm --init "${NETWORK[@]}" --user "$(id -u):$(id -g)" \
    --mount "type=bind,src=$REPO,dst=/workspace,readonly" \
    --mount "type=bind,src=$RUN,dst=/data" "${EXTRA[@]}" \
    --entrypoint bash "$IMAGE" /workspace/environments/hall_mu/navigation/entrypoint.sh \
    "${COMMAND[@]}" \
    2>&1 | tee -ai "$SESSION_LOG"
SESSION_STATUS=${PIPESTATUS[0]}
set -e
trap - INT
echo "Session exit code: $SESSION_STATUS" | tee -a "$SESSION_LOG"
if "$AUTO_VIDEO" && [[ -s "$RUN/trace/state.jsonl" ]]; then
    set +e
    bash "$HERE/run.sh" render "$RUN" 2>&1 | tee -ai "$SESSION_LOG"
    VIDEO_STATUS=${PIPESTATUS[0]}
    set -e
    if [[ "$VIDEO_STATUS" != 0 && "$SESSION_STATUS" == 0 ]]; then SESSION_STATUS=$VIDEO_STATUS; fi
fi
exit "$SESSION_STATUS"
