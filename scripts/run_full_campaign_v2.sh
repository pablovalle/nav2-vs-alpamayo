#!/usr/bin/env bash
set -euo pipefail

# Sequential + dual-GPU campaign runner (resumable: re-running skips already saved runs).
# Runs the full Nav2 vs Alpamayo vs Alpamayo+Shield comparison on Go2 & G1, followed by
# the Unitree G1 head-camera ablation (Alpamayo Pure + Alpamayo Shield).
#
# Usage inside containers:
#   # Option 1 — Split cleanly across your 2 GPU containers in parallel (recommended, ~2x faster):
#   #   In container `receptionist` (GPU 2):
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_go2
#   #   In container `receptionist_g1` (GPU 0):
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh container_g1
#
#   # Option 2 — Everything sequentially in a single container:
#   bash /opt/receptionist/experiments/nav2_vs_alpamayo/run_full_campaign_v2.sh all

MODE="${1:-}"
ROOT="${CAMPAIGN_RESULTS_BASE:-/workspace/results/campaign_v2}"
export ISAAC_EULA_ACCEPTED="${ISAAC_EULA_ACCEPTED:-YES}"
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

    *)
        echo "Uso: bash $0 {container_go2|container_g1|all}" >&2
        echo "  container_go2 -> En 'receptionist' (GPU 2): Go2 (180) + G1 d455 (120) = 300 runs" >&2
        echo "  container_g1  -> En 'receptionist_g1' (GPU 0): G1 normal (180) + G1 benchmark (120) + G1 tilted_up (120) = 420 runs" >&2
        echo "  all           -> Todo seguido en un solo contenedor (720 runs)" >&2
        exit 2
        ;;
esac

echo ""
echo "=================================================================="
echo "[$(date '+%Y-%m-%d %H:%M:%S')] CAMPAÑA '${MODE}' COMPLETADA EN ${ROOT}"
echo "=================================================================="
