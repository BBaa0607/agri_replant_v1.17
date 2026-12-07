#!/usr/bin/env bash
# ROS setup files read optional unset variables, so nounset is enabled only
# after all underlays have been sourced.
set -eo pipefail

if [[ $# -lt 1 ]]; then
  echo "用法: $0 <run_dir> [ros2 launch 参数...]" >&2
  exit 2
fi

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
run_dir="$(readlink -f "$1")"
shift

if [[ ! -f "$run_dir/experiment.yaml" ]]; then
  echo "不是标准实验目录，缺少 $run_dir/experiment.yaml" >&2
  exit 2
fi
if [[ ! -f "$run_dir/input/missing_points.csv" ]]; then
  echo "缺少输入文件 $run_dir/input/missing_points.csv" >&2
  exit 2
fi

px4_ros2_ws="${PX4_ROS2_WS:-/home/bb88/research/px4_ros2_ws}"
agri_replant_install="${AGRI_REPLANT_INSTALL:-$workspace_root/install}"
source /opt/ros/humble/setup.bash
source "$px4_ros2_ws/install/setup.bash"
source "$agri_replant_install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOG_DIR="$run_dir/ros"
export AGRI_REPLANT_EXPERIMENT_ROOT="$workspace_root/experiments"
mkdir -p "$ROS_LOG_DIR"

python3 "$workspace_root/tools/experiment_state.py" \
  start "$run_dir" "$@"

status=0
finalize_experiment() {
  python3 "$workspace_root/tools/experiment_state.py" \
    end "$run_dir" --return-code "$status" || true
}
trap finalize_experiment EXIT
trap 'status=130; exit 130' INT
trap 'status=143; exit 143' TERM

set +e
ros2 launch agri_replant_bridge closed_loop.launch.py \
  run_dir:="$run_dir" "$@"
status=$?
set -e
exit "$status"
