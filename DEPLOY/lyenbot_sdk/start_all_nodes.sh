#!/usr/bin/env bash
# 需要图形环境：为服务器 / 命令发布 / 状态订阅各开一个终端窗口。
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="${HOME}/.local/lyenbot_deps/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

if ! command -v gnome-terminal &>/dev/null; then
  echo "未找到 gnome-terminal。请手动开三个终端分别运行：" >&2
  echo "  1) ${ROOT}/run_sdk_server.sh" >&2
  echo "  2) ${ROOT}/example/dds_cpp/run_dds_cmd_publisher.sh --topic rt/low_cmd --domain ${ROS_DOMAIN_ID}" >&2
  echo "  3) ${ROOT}/example/dds_cpp/run_dds_state_subscriber.sh --rate 50 --slots 0 --log ${ROOT}/motor_data.csv" >&2
  exit 1
fi

gnome-terminal --tab --title="lyenbot_sdk_server" -- bash -lc "cd \"${ROOT}\" && ./run_sdk_server.sh; exec bash" \
  --tab --title="dds_cmd_publisher" -- bash -lc "cd \"${ROOT}\" && ./example/dds_cpp/run_dds_cmd_publisher.sh --topic rt/low_cmd --domain ${ROS_DOMAIN_ID}; exec bash" \
  --tab --title="dds_state_subscriber" -- bash -lc "cd \"${ROOT}\" && ./example/dds_cpp/run_dds_state_subscriber.sh --rate 50 --slots 0 --log \"${ROOT}/motor_data.csv\"; exec bash"
