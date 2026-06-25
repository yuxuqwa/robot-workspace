#!/usr/bin/env bash
# 无图形界面时在后台启动节点（日志写入 logs/）
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "${ROOT}/logs"
export LD_LIBRARY_PATH="${HOME}/.local/lyenbot_deps/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "[INFO] Starting lyenbot_sdk_server -> logs/server.log"
nohup "${ROOT}/run_sdk_server.sh" >>"${ROOT}/logs/server.log" 2>&1 &
echo $! >"${ROOT}/logs/server.pid"
sleep 2

echo "[INFO] Starting dds_cmd_publisher -> logs/cmd_publisher.log"
nohup "${ROOT}/example/dds_cpp/run_dds_cmd_publisher.sh" --topic rt/low_cmd --domain "${ROS_DOMAIN_ID}" \
  >>"${ROOT}/logs/cmd_publisher.log" 2>&1 &
echo $! >"${ROOT}/logs/cmd_publisher.pid"

echo "[INFO] Starting dds_state_subscriber -> logs/subscriber.log , motor_data.csv"
nohup "${ROOT}/example/dds_cpp/run_dds_state_subscriber.sh" --rate 50 --slots 0 --log "${ROOT}/motor_data.csv" \
  >>"${ROOT}/logs/subscriber.log" 2>&1 &
echo $! >"${ROOT}/logs/subscriber.pid"

echo "[INFO] PIDs: server=$(cat "${ROOT}/logs/server.pid") cmd=$(cat "${ROOT}/logs/cmd_publisher.pid") sub=$(cat "${ROOT}/logs/subscriber.pid")"
echo "[INFO] Stop: kill \$(cat logs/*.pid)"
