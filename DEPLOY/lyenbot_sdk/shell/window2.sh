#!/bin/bash

# --- 配置部分 ---
TARGET_MAC="83:29:01:07:63:78"
CHECK_INTERVAL=2      # 检查频率（秒）
REPORT_GAP=2          # 未连接时提示间隔

# 内部变量
LAST_STATE=0
COUNTER=0

echo "$(date '+[%H:%M:%S]') 等待手柄连接中..."

# --- 脚本 1 部分：连接检测循环 ---
while true; do
    # 检查连接状态
    IF_CONNECTED=$(bluetoothctl info $TARGET_MAC 2>/dev/null | grep -q "Connected: yes" && echo "yes" || echo "no")

    if [ "$IF_CONNECTED" = "yes" ]; then
        echo "$(date '+[%H:%M:%S]') 手柄连接成功！准备启动后端服务..."
        # 关键点：连接成功后跳出循环
        break
    else
        # 未连接状态下的处理
        if [ $LAST_STATE -ne 2 ] || [ $COUNTER -le 0 ]; then
            echo "$(date '+[%H:%M:%S]') 未连接，正在尝试连接 02样机手柄..."
            LAST_STATE=2
            COUNTER=$REPORT_GAP
        fi
        
        # 尝试连接
        bluetoothctl connect $TARGET_MAC > /dev/null 2>&1
        
        # 计数器递减
        COUNTER=$((COUNTER - CHECK_INTERVAL))
    fi

    sleep $CHECK_INTERVAL
done

# --- 脚本 2 部分：连接成功后执行 ---
echo "$(date '+[%H:%M:%S]') 正在切换目录并启动服务..."

cd ~/workspace/DEPLOY/lyenbot_sdk || { echo "错误：无法进入目录"; exit 1; }

./build_unitree/lyenbot_sdk_server_support_unitree_sdk --config config/lyenbot_sdk_23dof.yaml
