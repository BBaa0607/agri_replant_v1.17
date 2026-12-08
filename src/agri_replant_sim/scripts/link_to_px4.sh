#!/usr/bin/env bash
# 将 agri_replant_sim 的农田世界 (.sdf) 与离线资产 (models/) 软链接到 PX4-Autopilot。
# 用法：
#   bash src/agri_replant_sim/scripts/link_to_px4.sh [PX4-Autopilot根目录]
# 默认指向 /home/bb88/research/PX4_Dev/PX4-Autopilot
set -euo pipefail

px4_arg="${1:-/home/bb88/research/PX4_Dev/PX4-Autopilot}"
px4_dir="$(readlink -f "$px4_arg")"
pkg_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

px4_worlds="$px4_dir/Tools/simulation/gz/worlds"
px4_models="$px4_dir/Tools/simulation/gz/models"

if [[ ! -d "$px4_worlds" || ! -d "$px4_models" ]]; then
  echo "错误: 未找到 $px4_worlds 或 $px4_models，请确认传入的是 PX4-Autopilot 根目录。" >&2
  exit 1
fi

for sdf in "$pkg_dir"/world/*.sdf; do
  name="$(basename "$sdf")"
  ln -sfn "$sdf" "$px4_worlds/$name"
  echo "[LINK] $px4_worlds/$name -> $sdf"
done

for model_dir in "$pkg_dir"/models/*; do
  [[ -d "$model_dir" ]] || continue
  mname="$(basename "$model_dir")"
  ln -sfn "$model_dir" "$px4_models/$mname"
  echo "[LINK] $px4_models/$mname -> $model_dir"
done

echo ""
echo "完成！现在进入 $px4_dir 直接运行即可（无需手动 export GZ_SIM_RESOURCE_PATH）："
echo "  PX4_GZ_WORLD=mission02_z1 make px4_sitl gz_x500"
echo "  PX4_GZ_WORLD=mission02_paddy make px4_sitl gz_x500"
