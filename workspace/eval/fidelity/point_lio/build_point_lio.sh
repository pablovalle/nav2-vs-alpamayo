#!/usr/bin/env bash
# Reproducible fetch, patch, and Release build of Point-LIO for ROS 2 Humble.
#
# Upstream provenance:
#   - Original algorithm: https://github.com/hku-mars/Point-LIO (BSD-3-Clause)
#   - Official Unitree L1/L2 adaptation: https://github.com/unitreerobotics/point_lio_unilidar
#     (v2.0.2, commit 18ed5976d8fab2bd8a5148c26a40692bd3c0dc91; LICENSE is GNU GPL v2)
#   - Selected ROS 2 Humble port: https://github.com/dfloreaa/point_lio_ros2
#     (pinned commit a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7; LICENSE is GNU GPL v2)
#
# Usage:
#   # Standard Ubuntu 22.04 / ROS 2 Humble apt environment (requires libpcl-dev, ros-humble-pcl-conversions):
#   bash eval/fidelity/point_lio/build_point_lio.sh --workspace /opt/point_lio_ws
#
#   # Isolated Conda robostack-humble environment (e.g. HPC where pcl lives in a separate prefix):
#   bash eval/fidelity/point_lio/build_point_lio.sh \
#     --workspace "$PWD/point_lio_ws" --mode conda --pcl-prefix "$PCL_PREFIX" \
#     --pcl-conversions-header /path/to/pcl_conversions.h
set -eo pipefail

HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
PATCH_FILE="$HERE/point_lio_ros2_a8e2d0d.patch"
POINT_LIO_REPO="${POINT_LIO_REPO:-https://github.com/dfloreaa/point_lio_ros2.git}"
POINT_LIO_COMMIT="a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7"

WORKSPACE=""
MODE="apt"
PCL_PREFIX=""
PCL_CONV_HEADER=""
JOBS="${JOBS:-$(nproc)}"
KEEP_BUILD="false"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace) WORKSPACE="$2"; shift 2 ;;
    --mode) MODE="$2"; shift 2 ;;
    --pcl-prefix) PCL_PREFIX="$2"; shift 2 ;;
    --pcl-conversions-header) PCL_CONV_HEADER="$2"; shift 2 ;;
    --jobs) JOBS="$2"; shift 2 ;;
    --keep-build) KEEP_BUILD="true"; shift ;;
    -h|--help)
      awk 'NR>1 { if (/^#/) { sub(/^# ?/, ""); print } else exit }' "$0"
      exit 0
      ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

[[ -n "$WORKSPACE" ]] || { echo "Pass --workspace <path>" >&2; exit 2; }
[[ -f "$PATCH_FILE" ]] || { echo "Missing patch file: $PATCH_FILE" >&2; exit 2; }
[[ "$MODE" == "apt" || "$MODE" == "conda" ]] || { echo "--mode must be apt or conda" >&2; exit 2; }

mkdir -p "$WORKSPACE/src"
SRC_DIR="$WORKSPACE/src/point_lio"
rm -rf "$SRC_DIR"
git clone "$POINT_LIO_REPO" "$SRC_DIR"
git -C "$SRC_DIR" checkout "$POINT_LIO_COMMIT"
ACTUAL_COMMIT=$(git -C "$SRC_DIR" rev-parse HEAD)
[[ "$ACTUAL_COMMIT" == "$POINT_LIO_COMMIT" ]] || {
  echo "Expected commit $POINT_LIO_COMMIT, got $ACTUAL_COMMIT" >&2
  exit 1
}
git -C "$SRC_DIR" apply "$PATCH_FILE"

CMAKE_ARGS=(-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF)
if [[ "$MODE" == "apt" ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  [[ -n "${CONDA_PREFIX:-}" ]] || { echo "Activate the robostack-humble conda environment first" >&2; exit 2; }
  [[ -n "$PCL_PREFIX" && -d "$PCL_PREFIX" ]] || { echo "--mode conda requires --pcl-prefix <dir>" >&2; exit 2; }
  # shellcheck disable=SC1091
  source "$CONDA_PREFIX/setup.bash"
  CMAKE_ARGS+=(
    "-DCMAKE_PREFIX_PATH=$PCL_PREFIX;$CONDA_PREFIX"
    "-DCMAKE_INSTALL_RPATH=$PCL_PREFIX/lib;$CONDA_PREFIX/lib"
    -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON
  )
  if [[ -n "$PCL_CONV_HEADER" ]]; then
    [[ -f "$PCL_CONV_HEADER" ]] || { echo "Missing --pcl-conversions-header: $PCL_CONV_HEADER" >&2; exit 2; }
    mkdir -p "$SRC_DIR/include/pcl_conversions"
    # Strip unused pcl_msgs helper overloads so robostack-humble builds without ros-humble-pcl-msgs.
    python3 - "$PCL_CONV_HEADER" "$SRC_DIR/include/pcl_conversions/pcl_conversions.h" "$SRC_DIR/CMakeLists.txt" <<'PY'
import re, sys
from pathlib import Path

src_h, dst_h, cmake = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
txt = re.sub(r'#include\s+<pcl_msgs/[^>]+>\s*\n', '', src_h.read_text(encoding='utf-8'))
lines = txt.splitlines(keepends=True)
out, i = [], 0
while i < len(lines):
    head = ''.join(lines[i:i + 5])
    if (('inline' in lines[i] and 'pcl_msgs' in ''.join(lines[i:i + 3]))
            or ('struct ' in lines[i] and 'pcl_msgs' in head)):
        depth, started = 0, False
        while i < len(lines):
            depth += lines[i].count('{') - lines[i].count('}')
            if '{' in lines[i]:
                started = True
            i += 1
            if started and depth == 0:
                break
        continue
    out.append(lines[i])
    i += 1
dst_h.write_text(''.join(out), encoding='utf-8')
cm = cmake.read_text(encoding='utf-8')
cm = cm.replace('find_package(pcl_conversions REQUIRED)\n', '')
cm = cm.replace('  pcl_conversions\n', '')
cmake.write_text(cm, encoding='utf-8')
PY
  fi
fi

(
  cd "$WORKSPACE"
  colcon --log-base "$WORKSPACE/log" build \
    --base-paths "$WORKSPACE/src" \
    --build-base "$WORKSPACE/build" \
    --install-base "$WORKSPACE/install" \
    --parallel-workers "$JOBS" \
    --cmake-args "${CMAKE_ARGS[@]}"
)

if [[ -f "$SRC_DIR/LICENSE" ]]; then
  install -m 644 "$SRC_DIR/LICENSE" "$WORKSPACE/install/point_lio/share/point_lio/LICENSE"
fi

if [[ "$KEEP_BUILD" != "true" ]]; then
  rm -rf "$WORKSPACE/build" "$WORKSPACE/log"
fi

echo "Point-LIO built cleanly into $WORKSPACE/install (commit $POINT_LIO_COMMIT + patch)"
