# 检测用的 CAN 接口（你用 can0）
CAN_IF="can0"
# 测试帧 ID 和数据
TEST_ID="123"
TEST_DATA="1122334455667788"



echo 123 | sudo -S udevadm control --reload-rules
echo 123 | sudo -S udevadm trigger

ls -l /dev/input/js_xbox
ls -l /dev/tty_IMU



#!/bin/bash

# ====================== 【可配置项】在这里修改 ======================
CAN_IF="can0"                 # 自检使用的CAN口
TEST_ID="123"                 # 测试帧ID
TEST_DATA="1122334455667788"  # 测试数据
SUDO_PASS="123"               # 你的sudo密码
BITRATE=1000000
TXQLEN=2000
TERMINATION=120
cd 
# 配置 gs_usb.ko 路径
GS_USB_KO="/home/lyenbot-15/workspace/DEPLOY/6.8_gs_usb_l/gs_usb.ko"

# 【新增】配置 candump 日志保存目录（会自动按时间生成日志）
LOG_DIR="/home/lyenbot-15/workspace/DEPLOY/lyenbot_sdk/log/can_log"
# ====================================================================

# ====================== 颜色定义 ======================
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

info() {
    echo -e "${GREEN}[INFO] $*${NC}"
}

error_exit() {
    echo -e "${RED}[ERROR] $*${NC}"
    exit 1
}

run_cmd() {
    local cmd="$*"
    echo -e "${YELLOW}[RUN] $cmd${NC}"
    eval "$cmd"
    local ret=$?
    if [ $ret -ne 0 ]; then
        error_exit "命令执行失败：$cmd"
    fi
}

# ============================== 初始化开始 ==============================
info "================================================"
info "          CAN 模块初始化 + 强校验脚本"
info "================================================"

# 1. 关闭所有 CAN 接口
info "1. 关闭所有 CAN 接口"
for i in 0 1 2 3; do
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i down 2>/dev/null
done
info "✅ 所有 CAN 接口已关闭"

# 2. 卸载驱动
info "2. 卸载旧 CAN 驱动"
run_cmd echo "$SUDO_PASS" | sudo -S rmmod gs_usb 2>/dev/null || true
run_cmd echo "$SUDO_PASS" | sudo -S rmmod can-raw 2>/dev/null || true
run_cmd echo "$SUDO_PASS" | sudo -S rmmod can-dev 2>/dev/null || true
run_cmd echo "$SUDO_PASS" | sudo -S rmmod can 2>/dev/null || true
info "✅ 驱动卸载完成"

# 3. 加载核心驱动
info "3. 加载 CAN 核心驱动"
run_cmd echo "$SUDO_PASS" | sudo -S modprobe can
run_cmd echo "$SUDO_PASS" | sudo -S modprobe can-dev
run_cmd echo "$SUDO_PASS" | sudo -S modprobe can-raw
info "✅ 核心驱动加载成功"

# 4. 加载自定义 gs_usb 驱动
info "4. 加载自定义 gs_usb 驱动"
if [ ! -f "$GS_USB_KO" ]; then
    error_exit "驱动文件不存在：$GS_USB_KO"
fi
run_cmd echo "$SUDO_PASS" | sudo -S insmod "$GS_USB_KO"
info "✅ gs_usb 驱动加载成功：$GS_USB_KO"

# 5. 等待设备枚举
info "5. 等待 USB 设备枚举（2s）"
run_cmd sleep 2

# 6. 检查是否生成 CAN 设备
info "6. 检查 CAN 设备是否识别"
CAN_LIST=$(ip link show | grep can | head -10)
if [ -z "$CAN_LIST" ]; then
    error_exit "未检测到任何 CAN 接口，驱动或硬件异常！"
fi
info "✅ 检测到 CAN 设备："
echo "$CAN_LIST"

# 7. 配置所有 CAN 接口
info "7. 配置 CAN 接口（波特率、终端电阻、队列）"
for i in 0 1 2 3; do
    info "→ 配置 can$i"
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i down
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i txqueuelen $TXQLEN
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i type can bitrate $BITRATE
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i type can termination $TERMINATION ackless on
    run_cmd echo "$SUDO_PASS" | sudo -S ip link set can$i up
done
info "✅ 所有 CAN 接口配置完成"

# 8. 检查接口状态是否 UP
info "8. 检查 CAN 接口状态"
for i in 0 1 2 3; do
    state=$(ip link show can$i | grep -oP 'state \K[A-Z]+')
    if [ "$state" != "UP" ]; then
        error_exit "can$i 状态异常：$state"
    fi
    info "✅ can$i 状态：UP"
done

# 9. 模式自检（回环测试）
info "9. 运行模式自检（回环测试）"
candump -n 1 -t 0.5 $CAN_IF > /tmp/can_mode_test.log 2>/dev/null &
PID=$!
sleep 0.1

run_cmd cansend $CAN_IF $TEST_ID#$TEST_DATA >/dev/null 2>&1
wait $PID 2>/dev/null

if grep -q "$TEST_ID" /tmp/can_mode_test.log; then
    info "❌ 检测结果：【模式2 - 回环模式 / 自发自收】"
else
    info "✅ 检测结果：【模式3 - 正常总线模式】"
fi

info "================================================"
info "              初始化全部成功！"
info "          开始实时监听所有 CAN 报文..."
info "================================================"

# ====================== 日志记录 ======================
# 自动创建日志目录
run_cmd mkdir -p "$LOG_DIR"

# 生成带时间戳的日志文件名
LOG_FILE="$LOG_DIR/can_log_$(date +%m%d_%H%M).log"

info "📝 日志将保存到：$LOG_FILE"
info "================================================"

# 抓包并同时保存日志（屏幕显示 + 写入文件）
run_cmd candump any -t z 2>&1 | tee "$LOG_FILE"


