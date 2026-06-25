#!/bin/bash
set -euo pipefail

# ==================== 颜色输出 ====================
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

info() { echo -e "${GREEN}[INFO] $*${NC}"; }
error() { echo -e "${RED}[ERROR] $*${NC}"; exit 1; }

# ==================== 安装USB设备规则 ====================
info "安装设备端口映射规则..."
sudo cp -v 99-lyenbot-port.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules

sudo udevadm trigger --subsystem-match=tty
sudo udevadm trigger --subsystem-match=input
sleep 0.5

info "检测设备别名："
ls -l /dev/input/js_xbox || true
ls -l /dev/tty_IMU || true

# ==================== 编译驱动 ====================
info "开始编译 gs_usb 驱动..."
cd "$(dirname "$0")/gs_usb_module" || exit 1
make clean
make

# ==================== 关闭 CAN 接口 ====================
info "关闭所有 CAN 接口..."
for i in 0 1 2 3; do
    sudo ip link set can$i down 2>/dev/null || true
done

# ==================== 卸载旧驱动 ====================
info "卸载旧驱动..."
sudo rmmod -f gs_usb 2>/dev/null || true
sudo rmmod can_raw 2>/dev/null || true
sudo rmmod can_dev 2>/dev/null || true
sudo rmmod can 2>/dev/null || true

# ==================== 加载依赖 ====================
info "加载 CAN 核心依赖..."
sudo modprobe can
sudo modprobe can-dev
sudo modprobe can-raw
sudo modprobe usbcore

# ==================== 加载自定义驱动 ====================
DRIVER_PATH="$(pwd)/gs_usb.ko"
info "加载驱动：$DRIVER_PATH"
sudo insmod "$DRIVER_PATH"

# ==================== 看 lsmod ====================
echo -e "\n✅ 驱动加载成功！"
echo "== 已加载的 gs_usb 模块信息 =="
lsmod | grep gs_usb

echo -e "\n✅ 驱动文件路径：$DRIVER_PATH"






# 3. 安装手柄驱动
echo -e "\n[2/5] 正在安装手柄驱动 xpadneo..."
cd ../xpadneo || exit
sudo ./install.sh
cd ..

