#!/bin/bash
# 统一的环境变量设置脚本
# 用于解决 CycloneDDS 配置冲突和 Iceoryx 断言失败问题

# 设置 CycloneDDS 配置文件路径
export CYCLONEDDS_URI="file://${HOME}/.config/cyclonedds_config.xml"

# 设置 DDS Domain ID（默认 0）
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

# 设置 LD_LIBRARY_PATH 确保使用 unitree_sdk2 的 DDS 库
UNITREE_SDK2_ROOT="/workspace/PROJECTS/DEPLOY/unitree_sdk2"
if [ -d "${UNITREE_SDK2_ROOT}/thirdparty/lib" ]; then
    # 检测系统架构
    ARCH=$(uname -m)
    if [ -d "${UNITREE_SDK2_ROOT}/thirdparty/lib/${ARCH}" ]; then
        export LD_LIBRARY_PATH="${UNITREE_SDK2_ROOT}/thirdparty/lib/${ARCH}:${LD_LIBRARY_PATH}"
    else
        # 尝试常见的架构名称
        for arch in x86_64 aarch64; do
            if [ -d "${UNITREE_SDK2_ROOT}/thirdparty/lib/${arch}" ]; then
                export LD_LIBRARY_PATH="${UNITREE_SDK2_ROOT}/thirdparty/lib/${arch}:${LD_LIBRARY_PATH}"
                break
            fi
        done
    fi
fi

# 输出环境变量信息
echo "=== DDS 环境变量设置 ==="
echo "CYCLONEDDS_URI=${CYCLONEDDS_URI}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "LD_LIBRARY_PATH=${LD_LIBRARY_PATH}"
echo "========================="

# 检查配置文件是否存在
if [ ! -f "${HOME}/.config/cyclonedds_config.xml" ]; then
    echo "警告: CycloneDDS 配置文件不存在: ${HOME}/.config/cyclonedds_config.xml"
    echo "请确保配置文件已创建"
fi

