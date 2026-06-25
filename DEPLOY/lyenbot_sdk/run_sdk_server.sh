#!/usr/bin/env bash
# 启动 lyenbot_sdk_server（与 doc/DEPLOYMENT.md 一致）
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="${HOME}/.local/lyenbot_deps/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
CFG="${LYENBOT_CONFIG:-${ROOT}/config/lyenbot_sdk.yaml}"
exec "${ROOT}/build/lyenbot_sdk_server" --config "${CFG}" "$@"
