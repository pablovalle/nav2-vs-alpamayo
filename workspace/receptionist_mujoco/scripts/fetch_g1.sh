#!/usr/bin/env bash
set -euo pipefail

workspace=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
destination=${1:-"$workspace/assets/unitree_rl_gym"}
revision=276801e46c5d433564f24658bac64f254b7d2d4b

mkdir -p "$(dirname -- "$destination")"
if [[ -e "$destination" ]]; then
    printf 'G1 asset path already exists: %s\n' "$destination" >&2
    exit 1
fi
checkout=$(mktemp -d "$destination.download.XXXXXX")
trap 'if [[ -d "$checkout" ]]; then rm -rf -- "$checkout"; fi' EXIT

git clone --filter=blob:none --sparse --no-checkout https://github.com/unitreerobotics/unitree_rl_gym.git "$checkout"
git -C "$checkout" sparse-checkout set deploy/deploy_mujoco/configs deploy/pre_train/g1 resources/robots/g1_description
git -C "$checkout" checkout --detach "$revision"
python3 -c 'from pathlib import Path; import sys; Path(sys.argv[1]).rename(sys.argv[2])' "$checkout" "$destination"
