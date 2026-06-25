#!/bin/bash
# 运行仿真环境的统一脚本
# 解决 CycloneDDS 配置冲突和 Iceoryx 断言失败问题

set -e

# 获取脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 设置环境变量
export CYCLONEDDS_URI="file://${HOME}/.config/cyclonedds_config.xml"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

# 检查 CycloneDDS 配置文件
if [ ! -f "${HOME}/.config/cyclonedds_config.xml" ]; then
    echo "错误: CycloneDDS 配置文件不存在: ${HOME}/.config/cyclonedds_config.xml"
    echo "请先运行: mkdir -p ~/.config && cat > ~/.config/cyclonedds_config.xml << 'EOF'"
    echo "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
    echo "<CycloneDDS>"
    echo "  <Domain>"
    echo "    <Id>any</Id>"
    echo "    <General>"
    echo "      <NetworkInterfaceAddress>lo</NetworkInterfaceAddress>"
    echo "      <AllowMulticast>false</AllowMulticast>"
    echo "      <EnableMulticastLoopback>false</EnableMulticastLoopback>"
    echo "    </General>"
    echo "    <SharedMemory>"
    echo "      <Enable>false</Enable>"
    echo "    </SharedMemory>"
    echo "    <Iceoryx>"
    echo "      <Enable>false</Enable>"
    echo "    </Iceoryx>"
    echo "  </Domain>"
    echo "</CycloneDDS>"
    echo "EOF"
    exit 1
fi

echo "=== DDS 环境变量设置 ==="
echo "CYCLONEDDS_URI=${CYCLONEDDS_URI}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "========================="

# 检查可执行文件是否存在
SERVER_BIN="${SDK_ROOT}/unitree_port/build_unitree/lyenbot_sdk_server"
if [ ! -f "${SERVER_BIN}" ]; then
    echo "错误: 可执行文件不存在: ${SERVER_BIN}"
    echo "请先编译: cd ${SDK_ROOT}/unitree_port && mkdir -p build_unitree && cd build_unitree && cmake .. && make -j4"
    exit 1
fi

# 运行服务器
echo "启动 lyenbot_sdk_server..."
cd "${SDK_ROOT}"
"${SERVER_BIN}" --config config/lyenbot_sdk.yaml

