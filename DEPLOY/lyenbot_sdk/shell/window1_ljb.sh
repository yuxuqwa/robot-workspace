#!/bin/bash
# 启用严格模式：命令失败/未定义变量/管道错误立即终止脚本
set -euo pipefail

# ====================== 【用户可配置参数区】 ======================
# 用于自检的 CAN 接口名称
CAN_IF="can1"
# 自检使用的测试帧 ID
TEST_ID="123"
# 自检使用的测试数据
TEST_DATA="1122334455667788"
# 系统 sudo 密码
SUDO_PASS="123"
# CAN 总线波特率 1Mbps
BITRATE=1000000
# CAN 发送队列长度
TXQLEN=2000
# 终端电阻值 120Ω
TERMINATION=120
# 回环测试最大等待时间（秒）
LOOP_WAIT_SEC="1"

# 🔥 修复路径：使用 $HOME 确保正确识别用户目录
GS_USB_KO="$HOME/workspace/DEPLOY/lyenbot_sdk/drive/gs_usb_module/gs_usb.ko"

# CAN 日志保存目录
LOG_DIR="$HOME/workspace/DEPLOY/lyenbot_sdk/log/can_log"
# ====================================================================

# ====================== 【输出颜色定义】 ======================
RED='\033[0;31m'       # 红色（错误）
GREEN='\033[0;32m'     # 绿色（成功）
YELLOW='\033[1;33m'    # 黄色（警告）
BLUE='\033[0;34m'      # 蓝色（运行中）
NC='\033[0m'           # 无颜色（重置）

# ====================== 【通用功能函数】 ======================

# 输出普通信息（绿色）
info() {
    echo -e "${GREEN}[INFO] $*${NC}"
}

# 输出警告信息（黄色）
warn() {
    echo -e "${YELLOW}[WARN] $*${NC}"
}

# 输出错误信息并退出脚本（红色）
error() {
    echo -e "${RED}[ERROR] $*${NC}"
    exit 1
}

# 输出正在执行的命令（蓝色）
running() {
    echo -e "${BLUE}[RUN] $*${NC}"
}

# 执行命令并校验返回值，失败则报错退出
run() {
    local cmd="$*"
    running "$cmd"
    if ! eval "$cmd"; then
        error "命令执行失败：$cmd"
    fi
}

# 检查设备文件是否存在，不存在则报错退出
check_dev() {
    local dev="$1"
    if [ ! -e "$dev" ]; then
        error "设备不存在：$dev"
    fi
    info "✅ 设备正常：$dev"
    ls -l "$dev"
}

# 检查系统工具是否已安装
check_tool() {
    if ! command -v "$1" &> /dev/null; then
        error "工具未安装：$1，请先执行 sudo apt install can-utils"
    fi
}

# ====================== 【脚本启动界面】 ======================
echo -e "${GREEN}"
echo "========================================================"
echo "               机器人底盘启动脚本（增强版）"
echo "                  自动修复 + 强校验 + 抗干扰"
echo "========================================================"
echo -e "${NC}"

# ====================== 【依赖检查】 ======================
# 检查 cansend / candump 工具是否存在
check_tool cansend
check_tool candump

# ====================== 【udev 规则重载】 ======================
info "🔁 重载 udev 规则，确保设备别名生效..."
run echo "$SUDO_PASS" | sudo -S udevadm control --reload-rules
run echo "$SUDO_PASS" | sudo udevadm trigger --subsystem-match=tty
run echo "$SUDO_PASS" | sudo udevadm trigger --subsystem-match=input
run sleep 1

# ====================== 【外设设备检查】 ======================
info "🎮 检查 Xbox 手柄设备 /dev/input/js_xbox"
check_dev "/dev/input/js_xbox"

info "🧭 检查 IMU 串口设备 /dev/tty_IMU"
check_dev "/dev/tty_IMU"

info "🔌 自动设置 USB 串口权限为 666"
run echo "$SUDO_PASS" | sudo -S chmod 666 /dev/ttyUSB* || true

# ====================== 【CAN 模块初始化】 ======================
info "🔌 关闭所有 CAN 接口，避免冲突"
for i in 0 1 2 3; do
    run echo "$SUDO_PASS" | sudo -S ip link set can$i down 2>/dev/null || true
done

info "🔌 卸载旧的 CAN 驱动，防止加载异常"
run echo "$SUDO_PASS" | sudo -S rmmod gs_usb 2>/dev/null || true
run echo "$SUDO_PASS" | sudo -S rmmod can-raw 2>/dev/null || true
run echo "$SUDO_PASS" | sudo -S rmmod can-dev 2>/dev/null || true
run echo "$SUDO_PASS" | sudo -S rmmod can 2>/dev/null || true

info "🔌 加载 CAN 核心驱动模块"
run echo "$SUDO_PASS" | sudo -S modprobe can
run echo "$SUDO_PASS" | sudo -S modprobe can-dev
run echo "$SUDO_PASS" | sudo -S modprobe can-raw

info "🔌 加载自定义 gs_usb 驱动"
# 🔥 修复：检查驱动文件是否存在（使用正确 $HOME 路径）
if [ ! -f "$GS_USB_KO" ]; then
    error "驱动文件不存在：$GS_USB_KO"
fi
run echo "$SUDO_PASS" | sudo -S insmod "$GS_USB_KO"
# 等待 USB 设备枚举
run sleep 2

# ====================== 【CAN 设备扫描】 ======================
info "🔍 扫描系统 CAN 设备"
CAN_LIST=$(ip link show | grep can || true)
# 未找到 CAN 设备则退出
if [ -z "$CAN_LIST" ]; then
    error "未找到 CAN 设备，请检查 USB 连接或驱动"
fi
info "✅ 检测到 CAN 设备："
echo "$CAN_LIST"

# ====================== 【CAN 总线参数配置（抗干扰最优）】 ======================
info "⚙️ 配置 CAN 抗干扰最优参数（采样点0.8，SJW=1）"
for i in 0 1 2 3; do
    # 跳过不存在的 CAN 接口
    if ! ip link show can$i >/dev/null 2>&1; then
        continue
    fi
    
    run echo "$SUDO_PASS" | sudo -S ip link set can$i down
    run echo "$SUDO_PASS" | sudo -S ip link set can$i txqueuelen $TXQLEN
    # 配置波特率、采样点、SJW、段长度（工业级稳定参数）
    run echo "$SUDO_PASS" | sudo -S ip link set can$i type can bitrate $BITRATE sample-point 0.80 sjw 1 prop-seg 6 phase-seg1 11 phase-seg2 4
    # 配置终端电阻（新模块不支持配置）
    # run echo "$SUDO_PASS" | sudo -S ip link set can$i type can termination $TERMINATION
    # 启用 CAN 接口
    run echo "$SUDO_PASS" | sudo -S ip link set can$i up
done

# ====================== 【CAN 接口状态检查】 ======================
info "✅ 检查 CAN 接口状态是否正常 UP"
for i in 0 1 2 3; do
    if ! ip link show can$i >/dev/null 2>&1; then
        continue
    fi
    # 提取接口状态
    state=$(ip link show can$i | grep -oP 'state \K[A-Z]+' || echo "UNKNOWN")
    # 状态不是 UP 则报错
    if [ "$state" != "UP" ]; then
        error "can$i 状态异常：$state"
    fi
    info "✅ can$i 状态：UP"
done

# ====================== 【CAN 回环测试（最终稳定版）】 ======================
info "📶 回环测试中，等待时间：${LOOP_WAIT_SEC}s"

# 清空临时日志文件
> /tmp/can_loop_test.log

# 后台启动 candump，只监听 1 帧报文
candump -n 1 "${CAN_IF}" >> /tmp/can_loop_test.log 2>/dev/null &
CANDUMP_PID=$!

# 发送 CAN 测试帧
cansend "${CAN_IF}" "${TEST_ID}#${TEST_DATA}" >/dev/null 2>&1

# 等待指定时间，确保报文能被接收
sleep "${LOOP_WAIT_SEC}"

# 强制杀死 candump 进程，防止卡死（核心修复）
kill "${CANDUMP_PID}" >/dev/null 2>&1 || true
wait "${CANDUMP_PID}" 2>/dev/null || true

# 判断日志中是否存在测试 ID，验证回环是否成功
if grep -q "${TEST_ID}" /tmp/can_loop_test.log; then
    info "✅ 回环测试成功！CAN 收发功能正常"
else
    error "❌ 回环测试失败！未收到回环报文，CAN 硬件或接线异常"
fi

# ====================== 【日志系统初始化】 ======================
info "📝 创建日志目录"
run mkdir -p "$LOG_DIR"
# 生成带时间戳的日志文件名
LOG_FILE="$LOG_DIR/can_log_$(date +%m%d_%H%M).log"
info "✅ 日志文件将保存到：$LOG_FILE"

# ====================== 【启动完成】 ======================
echo -e "\n${GREEN}"
echo "========================================================"
echo "                  🤖 启动完成！"
echo "          CAN 已配置最优抗干扰参数"
echo "           正在监听总线报文...（Ctrl+C 退出）"
echo "========================================================"
echo -e "${NC}"

# 启动 CAN 报文监听，同时输出到屏幕和日志文件
run candump any -t z 2>&1 | tee "$LOG_FILE"
