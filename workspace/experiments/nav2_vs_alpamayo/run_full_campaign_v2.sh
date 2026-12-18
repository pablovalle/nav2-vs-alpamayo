#!/usr/bin/env bash
set -euo pipefail

# Resumable campaign runner for the full Nav2 vs Alpamayo vs Alpamayo+Shield comparison
# on Go2 and G1, followed by the Unitree G1 head-camera ablation (Alpamayo Pure + Shield).
# Re-running skips already saved runs.
#
# Requirements:
#   - Accept the NVIDIA Isaac Sim EULA and export ISAAC_EULA_ACCEPTED=YES.
#   - Results root: CAMPAIGN_RESULTS_BASE if set, else /results/campaign_v2 when /results is
#     writable, else /workspace/results/campaign_v2.
#
# Usage inside the experiment/standalone container:
#   # Option 1 — Split across two GPU containers in parallel (recommended, ~2x faster):
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_go2
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_g1
#
#   # Option 2 — Everything sequentially in a single container:
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh all

MODE="${1:-}"
case "$MODE" in
    container_go2|container_g1|all) ;;
    *)
        echo "Uso: bash $0 {container_go2|container_g1|all}" >&2
        echo "  container_go2 -> Go2 (180) + G1 d455 (120) = 300 runs" >&2
        echo "  container_g1  -> G1 normal (180) + G1 benchmark (120) + G1 tilted_up (120) = 420 runs" >&2
        echo "  all           -> All blocks sequentially in one container (720 runs)" >&2
        exit 2
        ;;
esac

if [[ "${ISAAC_EULA_ACCEPTED:-}" != YES ]]; then
    echo "ERROR: Isaac Sim requires accepting the NVIDIA Isaac Sim EULA." >&2
    echo "Set ISAAC_EULA_ACCEPTED=YES explicitly after accepting the license, then re-run." >&2
    exit 2
fi
export ISAAC_EULA_ACCEPTED=YES
export OMNI_KIT_ACCEPT_EULA=YES

if [[ -n "${CAMPAIGN_RESULTS_BASE:-}" ]]; then
    ROOT="$CAMPAIGN_RESULTS_BASE"
elif [[ -d /results && -w /results ]]; then
    ROOT=/results/campaign_v2
else
    ROOT=/workspace/results/campaign_v2
fi
if ! mkdir -p "$ROOT" 2>/dev/null; then
    echo "ERROR: cannot create campaign results root: $ROOT" >&2
    echo "Export CAMPAIGN_RESULTS_BASE to a writable directory and re-run." >&2
    exit 2
fi
if [[ ! -w "$ROOT" ]]; then
    echo "ERROR: campaign results root is not writable: $ROOT" >&2
    echo "Export CAMPAIGN_RESULTS_BASE to a writable directory and re-run." >&2
    exit 2
fi

COMMON_ARGS=(--reps 1 --jobs 4 --isaacsim-jobs 1 --alpamayo-jobs 1)

run_block() {
    local label="$1"
    local out_dir="$2"
    local cam_preset="$3"
    shift 3
    echo ""
    echo "=================================================================="
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] INICIANDO: ${label}"
    echo "  RCPT_G1_CAMERA_PRESET=${cam_preset}"
    echo "  RCPT_RESULTS_ROOT=${out_dir}"
    echo "=================================================================="
    export RCPT_G1_CAMERA_PRESET="${cam_preset}"
    export RCPT_RESULTS_ROOT="${out_dir}"
    receptionist pilot "$@" "${COMMON_ARGS[@]}"
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] TERMINADO: ${label}"
}

case "$MODE" in
    container_go2)
        # 1) Go2 completo: Nav2 + Alpamayo Pure + Alpamayo Shield (180 runs)
        run_block "Go2 completo (Nav2 + Alpamayo Pure + Shield)" \
            "${ROOT}/go2" "normal" \
            --robots go2 --approaches nav2 alpamayo_pure alpamayo_shield

        # 2) Ablation cámara G1 — 1 bloque: alpamayo_g1_d455 (120 runs) -> total 300 runs
        run_block "G1 camera ablation — alpamayo_g1_d455 (-24.5 deg, 1.32 m, 90 deg)" \
            "${ROOT}/g1_cam_alpamayo_g1_d455" "alpamayo_g1_d455" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield
        ;;

    container_g1)
        # 1) G1 completo (cámara base normal): Nav2 + Alpamayo Pure + Alpamayo Shield (180 runs)
        run_block "G1 completo cámara normal (Nav2 + Alpamayo Pure + Shield)" \
            "${ROOT}/g1" "normal" \
            --robots g1 --approaches nav2 alpamayo_pure alpamayo_shield

        # 2) Ablation cámara G1 — 2 bloques: alpamayo_benchmark (120) + tilted_up (120) -> total 420 runs
        run_block "G1 camera ablation — alpamayo_benchmark (0 deg, 0.88 m, 120 deg, 512x512)" \
            "${ROOT}/g1_cam_alpamayo_benchmark" "alpamayo_benchmark" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield

        run_block "G1 camera ablation — tilted_up (0 deg, 1.18 m, 90 deg)" \
            "${ROOT}/g1_cam_tilted_up" "tilted_up" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield
        ;;

    all)
        # Todo secuencial en un único contenedor (720 runs totales)
        run_block "Go2 completo (Nav2 + Alpamayo Pure + Shield)" \
            "${ROOT}/go2" "normal" \
            --robots go2 --approaches nav2 alpamayo_pure alpamayo_shield

        run_block "G1 completo cámara normal (Nav2 + Alpamayo Pure + Shield)" \
            "${ROOT}/g1" "normal" \
            --robots g1 --approaches nav2 alpamayo_pure alpamayo_shield

        run_block "G1 camera ablation — alpamayo_benchmark (0 deg, 0.88 m, 120 deg, 512x512)" \
            "${ROOT}/g1_cam_alpamayo_benchmark" "alpamayo_benchmark" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield

        run_block "G1 camera ablation — tilted_up (0 deg, 1.18 m, 90 deg)" \
            "${ROOT}/g1_cam_tilted_up" "tilted_up" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield

        run_block "G1 camera ablation — alpamayo_g1_d455 (-24.5 deg, 1.32 m, 90 deg)" \
            "${ROOT}/g1_cam_alpamayo_g1_d455" "alpamayo_g1_d455" \
            --robots g1 --approaches alpamayo_pure alpamayo_shield
        ;;
esac

echo ""
echo "=================================================================="
echo "[$(date '+%Y-%m-%d %H:%M:%S')] CAMPAÑA '${MODE}' COMPLETADA EN ${ROOT}"
echo "=================================================================="
