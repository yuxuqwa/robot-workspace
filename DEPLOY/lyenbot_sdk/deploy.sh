#!/usr/bin/env bash
# 与 doc/DEPLOYMENT.md「快速部署脚本」一致；需在仓库根目录执行。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

echo "=== lyenbot_sdk 自动部署脚本 ==="

echo "[1/6] 安装系统依赖..."
sudo apt update
sudo apt install -y build-essential cmake git pkg-config libyaml-cpp-dev \
  python3 python3-pip python3-dev libssl-dev libasio-dev

echo "[2/6] 编译安装 CycloneDDS（若已存在目录则跳过克隆）..."
mkdir -p "${HOME}/.local/lyenbot_deps"
DEPS="${HOME}/.local/lyenbot_deps"
cd "${DEPS}"

if [ ! -d "cyclonedds" ]; then
  git clone https://github.com/eclipse-cyclonedds/cyclonedds.git
  cd cyclonedds
  git checkout 0.10.2
  mkdir -p build && cd build
  cmake .. -DCMAKE_INSTALL_PREFIX="${DEPS}" \
    -DBUILD_IDLC=ON -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF \
    -DENABLE_SHM=ON -DENABLE_SSL=OFF
  make -j"$(nproc)"
  make install
  cd "${DEPS}"
fi

echo "[3/6] 编译安装 CycloneDDS-CXX..."
if [ ! -d "cyclonedds-cxx" ]; then
  git clone https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git
  cd cyclonedds-cxx
  git checkout 0.10.2
  mkdir -p build && cd build
  cmake .. -DCMAKE_INSTALL_PREFIX="${DEPS}" \
    -DCMAKE_PREFIX_PATH="${DEPS}" \
    -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF
  make -j"$(nproc)"
  make install
  cd "${DEPS}"
fi

echo "[4/6] 编译 lyenbot_sdk..."
cd "${SCRIPT_DIR}"
mkdir -p build
cd build
export CMAKE_PREFIX_PATH="${DEPS}:${CMAKE_PREFIX_PATH:-}"
export PATH="${DEPS}/bin:${PATH}"
cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DMOTOR_SDK_ENABLE_DDS=ON \
  -DCMAKE_PREFIX_PATH="${DEPS}"
make -j"$(nproc)"

echo "[5/6] 配置文件..."
if [ ! -f "${SCRIPT_DIR}/config/lyenbot_sdk.yaml" ]; then
  cp "${SCRIPT_DIR}/config/lyenbot_sdk.yaml.example" "${SCRIPT_DIR}/config/lyenbot_sdk.yaml"
  echo "已创建 config/lyenbot_sdk.yaml（来自模板），请按硬件修改。"
fi

echo "[6/6] 写入环境变量提示..."
if ! grep -q "lyenbot_deps" "${HOME}/.bashrc" 2>/dev/null; then
  {
    echo ""
    echo "# lyenbot_sdk"
    echo "export LD_LIBRARY_PATH=\${HOME}/.local/lyenbot_deps/lib:\${LD_LIBRARY_PATH:-}"
    echo "export PATH=\${HOME}/.local/lyenbot_deps/bin:\${PATH:-}"
    echo "export ROS_DOMAIN_ID=0"
  } >>"${HOME}/.bashrc"
fi

chmod +x "${SCRIPT_DIR}/run_sdk_server.sh" \
  "${SCRIPT_DIR}/example/dds_cpp/run_dds_cmd_publisher.sh" \
  "${SCRIPT_DIR}/example/dds_cpp/run_dds_state_subscriber.sh" \
  "${SCRIPT_DIR}/start_all_nodes.sh" \
  "${SCRIPT_DIR}/start_all_nodes_background.sh" 2>/dev/null || true

echo ""
echo "部署完成。下一步：编辑 config/lyenbot_sdk.yaml，执行 source ~/.bashrc，然后 ./run_sdk_server.sh"
