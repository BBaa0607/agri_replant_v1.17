#!/usr/bin/env bash
# 按 mission_02 子区自动将无人机停在对应的水泥路起飞点并启动 PX4 SITL。
# 用法：
#   bash src/agri_replant_sim/scripts/start_px4_mission02.sh [Z1|Z2|Z3|Z4|Z5] [zone|full] [model_target]
# 示例：
#   bash src/agri_replant_sim/scripts/start_px4_mission02.sh Z1           # 在 mission02_z1 世界中停于 Z1 西侧水泥路 (-3.5, 7.0)
#   bash src/agri_replant_sim/scripts/start_px4_mission02.sh Z3           # 在 mission02_z3 世界中停于 Z3 南侧水泥路 (10.0, -5.5)
#   bash src/agri_replant_sim/scripts/start_px4_mission02.sh Z1 full      # 在 mission02_paddy 整田世界中停于 Z1 西侧水泥路 (-2.5, 8.0)
set -euo pipefail

zone_id="${1:-Z1}"
frame_mode="${2:-zone}"
model_target="${3:-gz_x500}"
px4_dir="${PX4_AUTOPILOT_DIR:-/home/bb88/research/PX4_Dev/PX4-Autopilot}"

pkg_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws_root="$(cd "$pkg_dir/../.." && pwd)"
meta_json="$ws_root/experiments/mission_02/zones/metadata.json"

zone_upper="$(echo "$zone_id" | tr '[:lower:]' '[:upper:]')"

read -r world_name depot_x depot_y depot_label < <(
  python3 - "$meta_json" "$zone_upper" "$frame_mode" <<'PY'
import json, sys
meta = json.load(open(sys.argv[1], encoding="utf-8"))
zone_id = sys.argv[2]
mode = sys.argv[3]
zones = {z["id"]: z for z in meta["zones"]}
if zone_id not in zones:
    raise SystemExit(f"未知子区: {zone_id}，可选: {', '.join(zones)}")
z = zones[zone_id]
if mode == "full":
    world = "mission02_paddy"
    x, y = z["sim_depot_field_xy_m"]
elif mode == "zone":
    world = f"mission02_{zone_id.lower()}"
    x, y = z["sim_depot_local_xy_m"]
else:
    raise SystemExit(f"未知坐标系模式: {mode}，可选: zone 或 full")
print(world, f"{x:.3f}", f"{y:.3f}", z["sim_depot_label"].replace(" ", "_"))
PY
)

# 1. 确保全部最新世界与模型资产已软链接到 PX4-Autopilot
bash "$pkg_dir/scripts/link_to_px4.sh" "$px4_dir" >/dev/null

# 2. 清理可能残留的后台 Gazebo 进程，防止 px4-rc.gzsim 误接入旧世界
pkill -f "gz sim" >/dev/null 2>&1 || true

# x500_base 内部自带 z=0.24 m 脚架偏置，此处给 z=0.02 m 使脚架稳落在 z=0.002 m 水泥路上
model_pose="${depot_x},${depot_y},0.02,0,0,0"
ekf2_mag_type="${PX4_PARAM_EKF2_MAG_TYPE:-6}"
sens_mag_autocal="${PX4_PARAM_SENS_MAG_AUTOCAL:-0}"
# 仅限 SITL：Gazebo Harmonic NavSat 实测延迟为 0 ms；严禁将 EKF2_GPS_DELAY=0 带入 CUAV X7+ Pro 实机
ekf2_gps_delay="${PX4_PARAM_EKF2_GPS_DELAY:-0.0}"

echo "================================================================"
echo "  子区 / 起飞点 : ${zone_upper} · ${depot_label}"
echo "  Gazebo 世界   : ${world_name}.sdf (模式=${frame_mode})"
echo "  起飞点位姿    : PX4_GZ_MODEL_POSE=${model_pose}"
echo "  PX4 机型目标  : ${model_target}"
echo "  EKF2 磁力计   : EKF2_MAG_TYPE=${ekf2_mag_type}, SENS_MAG_AUTOCAL=${sens_mag_autocal} (清零 CAL_MAG0/1 偏置)"
echo "  EKF2 GPS延迟  : EKF2_GPS_DELAY=${ekf2_gps_delay} ms (SITL 专用，匹配 Gazebo 零延迟)"
echo "================================================================"

cd "$px4_dir"
PX4_GZ_WORLD="$world_name" \
PX4_GZ_MODEL_POSE="$model_pose" \
PX4_GZ_FOLLOW="${PX4_GZ_FOLLOW:-}" \
PX4_PARAM_EKF2_MAG_TYPE="$ekf2_mag_type" \
PX4_PARAM_SENS_MAG_AUTOCAL="$sens_mag_autocal" \
PX4_PARAM_EKF2_GPS_DELAY="$ekf2_gps_delay" \
PX4_PARAM_CAL_MAG0_XOFF="${PX4_PARAM_CAL_MAG0_XOFF:-0.0}" \
PX4_PARAM_CAL_MAG0_YOFF="${PX4_PARAM_CAL_MAG0_YOFF:-0.0}" \
PX4_PARAM_CAL_MAG0_ZOFF="${PX4_PARAM_CAL_MAG0_ZOFF:-0.0}" \
PX4_PARAM_CAL_MAG1_XOFF="${PX4_PARAM_CAL_MAG1_XOFF:-0.0}" \
PX4_PARAM_CAL_MAG1_YOFF="${PX4_PARAM_CAL_MAG1_YOFF:-0.0}" \
PX4_PARAM_CAL_MAG1_ZOFF="${PX4_PARAM_CAL_MAG1_ZOFF:-0.0}" \
make px4_sitl "$model_target"
