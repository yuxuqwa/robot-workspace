# lyenbot_sdk 项目部署指南

本文档详细说明如何在新的电脑上部署和配置 lyenbot_sdk 项目。

## 目录

1. [系统要求](#系统要求)
2. [依赖安装](#依赖安装)
3. [项目编译](#项目编译)
4. [配置文件设置](#配置文件设置)
5. [验证安装](#验证安装)
6. [常见问题](#常见问题)

---

## 系统要求

### 操作系统
- **Ubuntu 22.04 LTS** (推荐) 或 Ubuntu 20.04 LTS
- Linux 内核版本：5.15+（支持 SocketCAN）

### 硬件要求
- CPU: x86_64 架构
- 内存: 至少 4GB RAM
- 存储: 至少 5GB 可用空间
- CAN 接口: 支持 SocketCAN 的 CAN 适配器（如 USB-CAN、PCIe-CAN 等）

### 软件要求
- CMake **3.20+**（与仓库根目录 `CMakeLists.txt` 一致）
- GCC 9+ 或 Clang 10+
- Python 3.8+（可选，脚本或 Python 调试）
- ROS2 Humble（可选）

将 `idlc` 放入 `PATH`，便于 CMake 调用 IDL 生成（安装 CycloneDDS 后通常位于 `${HOME}/.local/lyenbot_deps/bin`）：

```bash
export PATH="$HOME/.local/lyenbot_deps/bin:$PATH"
```

---

## 依赖安装

### 1. 系统基础依赖

```bash
sudo apt update
sudo apt install -y \
    build-essential \
    cmake \
    git \
    pkg-config \
    libyaml-cpp-dev \
    python3 \
    python3-pip \
    python3-dev \
    libssl-dev \
    libasio-dev
```

### 2. CycloneDDS 依赖库编译安装

**重要：** 项目需要特定版本的 CycloneDDS 库，必须从源码编译安装。

#### 2.1 创建依赖目录

```bash
mkdir -p ~/.local/lyenbot_deps
cd ~/.local/lyenbot_deps
```

#### 2.2 编译安装 CycloneDDS (C)

```bash
# 下载 CycloneDDS 源码（使用稳定版本）
git clone https://github.com/eclipse-cyclonedds/cyclonedds.git
cd cyclonedds
git checkout 0.10.2  # 使用稳定版本

# 编译安装
mkdir build && cd build
cmake .. \
    -DCMAKE_INSTALL_PREFIX=$HOME/.local/lyenbot_deps \
    -DBUILD_IDLC=ON \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_TESTING=OFF \
    -DENABLE_SHM=ON \
    -DENABLE_SSL=OFF

make -j$(nproc)
make install

cd ../..
```

#### 2.3 编译安装 CycloneDDS-CXX (C++)

**方法 1：从源码编译（推荐）**

```bash
# 下载 CycloneDDS-CXX 源码
git clone https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git
cd cyclonedds-cxx
git checkout 0.10.2  # 使用与 CycloneDDS 匹配的版本

# 编译安装
mkdir build && cd build
cmake .. \
    -DCMAKE_INSTALL_PREFIX=$HOME/.local/lyenbot_deps \
    -DCMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_TESTING=OFF

make -j$(nproc)
make install

cd ../..
```

**方法 2：使用项目目录中已有的编译好的库（如果网络问题无法克隆）**

如果遇到网络问题无法克隆 CycloneDDS-CXX 源码，可以使用项目目录中已有的编译好的库：

```bash
# 检查项目目录中是否有编译好的库
ls -lh /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/lib/

# 复制库文件到安装目录
mkdir -p ~/.local/lyenbot_deps/lib
cp /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/lib/libddscxx.so* ~/.local/lyenbot_deps/lib/
cp /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/lib/libcycloneddsidlcxx.so* ~/.local/lyenbot_deps/lib/

# 复制头文件
mkdir -p ~/.local/lyenbot_deps/include
cp -r /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/src/ddscxx/include/* ~/.local/lyenbot_deps/include/

# 复制 CMake 配置文件
mkdir -p ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX
cp /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/*Config.cmake ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/
cp /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/CMakeFiles/Export/*/CycloneDDS-CXXTargets*.cmake ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/

# 创建 Generate.cmake 占位文件（如果缺失）
mkdir -p ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/idlcxx
cat > ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/idlcxx/Generate.cmake << 'EOF'
# Generate.cmake placeholder
message(STATUS "CycloneDDS-CXX idlcxx module loaded")
EOF
```

#### 2.4 验证库安装

```bash
# 检查库文件是否存在
ls -lh ~/.local/lyenbot_deps/lib/libddsc*.so*
ls -lh ~/.local/lyenbot_deps/lib/libddscxx*.so*

# 应该看到类似输出：
# libddsc.so.2.0.0
# libddscxx.so.2.0.0
```

### 3. ROS2 安装（可选，仅用于 ROS2 示例）

如果只需要使用 DDS 节点，可以跳过此步骤。

```bash
# 设置 locale
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 添加 ROS2 源
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl gnupg lsb-release

# 添加 ROS2 GPG key
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo sh -c 'echo "deb [arch=$(dpkg --print-architecture)] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list'

# 安装 ROS2 Humble
sudo apt update
sudo apt install -y ros-humble-desktop

# 安装 ROS2 开发工具
sudo apt install -y \
    ros-humble-rqt \
    ros-humble-rqt-reconfigure \
    ros-humble-rqt-common-plugins \
    python3-colcon-common-extensions
```

---

## 项目编译

### 1. 获取项目源码

```bash
# 克隆项目（或复制项目目录）
cd ~
git clone <项目仓库地址> lyenbot_sdk
# 或直接复制项目目录到 ~/lyenbot_sdk
```

### 2. 设置环境变量

将以下内容添加到 `~/.bashrc` 或 `~/.zshrc`：

```bash
# lyenbot_sdk 依赖库与 idlc 路径（与 deploy.sh、启动脚本一致）
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:${LD_LIBRARY_PATH:-}
export PATH=$HOME/.local/lyenbot_deps/bin:${PATH:-}

# DDS Domain ID（默认 0）
export ROS_DOMAIN_ID=0

# ROS2 环境（如果安装了 ROS2）
# source /opt/ros/humble/setup.bash
```

然后执行：
```bash
source ~/.bashrc  # 或 source ~/.zshrc
```

### 3. 编译项目

```bash
cd ~/lyenbot_sdk

# 创建构建目录
mkdir -p build
cd build

# 清理旧的构建文件（如果之前编译过）
rm -f CMakeCache.txt
rm -rf CMakeFiles/

# 配置 CMake（确保设置 CMAKE_PREFIX_PATH，且能找到 idlc）
export CMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps:$CMAKE_PREFIX_PATH
export PATH=$HOME/.local/lyenbot_deps/bin:$PATH
cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DMOTOR_SDK_ENABLE_DDS=ON \
    -DCMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps

# 编译（使用所有 CPU 核心）
make -j$(nproc)

# 或者编译特定目标
make lyenbot_sdk_server
make dds_cmd_publisher
make dds_state_subscriber
```

**注意：** 如果遇到 CMake 配置错误，确保：
1. `CMAKE_PREFIX_PATH` 包含 `~/.local/lyenbot_deps`
2. 所有 CycloneDDS 和 CycloneDDS-CXX 的库文件和 CMake 配置文件都已正确安装
3. 清理旧的构建缓存（删除 `build/CMakeCache.txt` 和 `build/CMakeFiles/`）

### 4. 验证编译结果

```bash
# 检查可执行文件
ls -lh build/lyenbot_sdk_server
ls -lh build/dds_cmd_publisher
ls -lh build/dds_state_subscriber

# 应该看到三个可执行文件，大小约 1-4MB
```

---

## 配置文件设置

### 1. 复制配置文件模板

```bash
cd ~/lyenbot_sdk
cp config/lyenbot_sdk.yaml.example config/lyenbot_sdk.yaml
```

### 2. 编辑配置文件

使用文本编辑器打开 `config/lyenbot_sdk.yaml`：

```bash
nano config/lyenbot_sdk.yaml
# 或
vim config/lyenbot_sdk.yaml
```

### 3. 配置 CAN 总线

根据实际硬件配置修改 `can_buses` 部分：

```yaml
can_buses:
  - name: can0          # CAN 接口名称（根据实际硬件修改）
    bitrate: 1000000     # 波特率（1Mbps）
    enabled: true        # 是否启用
    auto_setup: true     # 是否自动配置（需要 root 权限）
    # 如果 auto_setup: false，需要手动配置 CAN 接口
    txqueuelen: 2000
    restart_ms: 100
    sndbuf_bytes: 0
    rcvbuf_bytes: 0
```

**手动配置 CAN 接口（如果 auto_setup: false）：**

```bash
# 检查 CAN 接口状态
ip link show can0

# 设置 CAN 接口（需要 root 权限）
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

# 验证配置（应该显示 state UP）
ip link show can0
```

**重要：** 在启动服务器节点之前，**必须确保 CAN 接口处于 UP 状态**，否则服务器会因 "Network is down" 错误而失败或出现段错误。

### 4. 配置电机参数

根据实际电机配置修改 `motors` 部分：

```yaml
motors:
  - slot_index: 0              # 电机槽位索引（0-34）
    joint_name: RHipPitch      # 关节名称（自定义）
    bus: can0                  # CAN 总线名称
    can_id: 0x06               # CAN ID（根据实际硬件修改）
    limits:
      q_min: -3.14             # 位置下限（rad）
      q_max: 3.14              # 位置上限（rad）
      dq_max: 30.0             # 速度上限（rad/s）
      tau_max: 60.0            # 力矩上限（Nm）
    verify:
      device_model: 0x0000     # 设备型号（用于验证）
      serial: 0x00000000       # 序列号
      uid: 0x00000000          # 唯一ID
      hw_version: 0x00000000  # 硬件版本
      sw_version: 0x00000000  # 软件版本
      motor_model: 0x0000      # 电机型号
      bootloader_version: 0x00000000
```

### 5. 配置 DDS 参数

```yaml
dds:
  domain_id: 0              # DDS Domain ID（必须与 ROS_DOMAIN_ID 一致）
  cmd_topic: rt/low_cmd     # 命令话题名称
  state_topic: rt/low_state # 状态话题名称
  use_crc32: true          # 是否使用 CRC32 校验
```

### 6. 配置安全参数

与解析器对齐的示例（必填项 `aux_data_sync_ticks`；可选字段见 `config/FORMAT.md`）：

```yaml
safety:
  cmd_timeout_ms: 30
  state_timeout_ms: 20
  control_hz: 200
  aux_data_sync_ticks: 20   # 必须 > 0
  round_delay_us: 500
  enable_aux: true
```

---

## 验证安装

### 1. 测试服务器节点

**重要：在启动服务器之前，确保 CAN 接口已启动！**

```bash
# 步骤 1：检查并启动 CAN 接口
ip link show can0  # 检查 CAN 接口状态
sudo ip link set can0 up  # 启动 CAN 接口（如果状态为 DOWN）

# 步骤 2：启动服务器
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0
./build/lyenbot_sdk_server --config config/lyenbot_sdk.yaml

# 如果看到错误，检查：
# 1. CAN 接口是否处于 UP 状态：ip link show can0
# 2. 配置文件路径是否正确
# 3. 是否有权限访问 CAN 接口（可能需要 sudo 或设置 capabilities）
```

### 2. 测试命令发布器

**终端 1：启动服务器**
```bash
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0
./run_sdk_server.sh
```

**终端 2：启动命令发布器**
```bash
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0
./example/dds_cpp/run_dds_cmd_publisher.sh --topic rt/low_cmd --domain 0

# 输入测试命令：
enable 0
pos 0 0.5
disable 0
```

### 3. 测试状态订阅器

**终端 3：启动状态订阅器**
```bash
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0
./example/dds_cpp/run_dds_state_subscriber.sh --rate 50 --slots 0 --log motor_data.csv
```

### 4. 一键启动测试

**重要：在启动节点之前，确保 CAN 接口已启动！**

```bash
# 步骤 1：启动 CAN 接口（如果需要）
sudo ip link set can0 up

# 步骤 2：启动所有节点
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0

# 方式 1：图形界面启动（每个节点在独立终端窗口）
./start_all_nodes.sh

# 方式 2：后台启动（适用于无图形界面环境）
./start_all_nodes_background.sh
# 日志文件：
# - 服务器: logs/server.log
# - 订阅器: logs/subscriber.log
# - 数据: logs/motor_data.csv
```

---

## 常见问题

### 1. 库路径问题

**错误：** `error while loading shared libraries: libddsc.so.2: cannot open shared object file`

**解决：**
```bash
# 确认库文件存在
ls -lh ~/.local/lyenbot_deps/lib/libddsc*.so*

# 设置库路径
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH

# 永久设置（添加到 ~/.bashrc）
echo 'export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH' >> ~/.bashrc
source ~/.bashrc
```

### 2. CAN 接口权限问题

**错误：** `RTNETLINK answers: Operation not permitted`

**解决：**
```bash
# 方法 1：使用 sudo（不推荐）
sudo ./build/lyenbot_sdk_server --config config/lyenbot_sdk.yaml

# 方法 2：设置 capabilities（推荐）
sudo setcap cap_net_admin+ep ./build/lyenbot_sdk_server

# 方法 3：手动配置 CAN 接口，设置 auto_setup: false
sudo ip link set can0 up
# 然后在配置文件中设置 auto_setup: false
```

### 3. DDS 发现失败

**错误：** 节点之间无法通信

**解决：**
```bash
# 确认所有节点使用相同的 Domain ID
export ROS_DOMAIN_ID=0

# 确认防火墙未阻止 UDP 组播
sudo ufw allow 7400:7500/udp

# 检查网络接口
ip addr show
```

### 4. 编译错误

**错误 1：** `Could not find a package configuration file provided by "CycloneDDS"` 或 `CycloneDDS-CXX`

**解决：**
```bash
# 确认 CycloneDDS 已正确安装
ls -lh ~/.local/lyenbot_deps/lib/libddsc*.so*
ls -lh ~/.local/lyenbot_deps/lib/libddscxx*.so*

# 确认 CMake 配置文件存在
ls -lh ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/

# 设置 CMAKE_PREFIX_PATH
export CMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps:$CMAKE_PREFIX_PATH

# 清理旧的构建文件
cd build
rm -f CMakeCache.txt
rm -rf CMakeFiles/

# 重新配置和编译
cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DMOTOR_SDK_ENABLE_DDS=ON \
    -DCMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps
make -j$(nproc)
```

**错误 2：** `CMake Error: The current CMakeCache.txt directory ... is different than the directory ...`

**原因：** 项目路径改变或在不同用户下编译

**解决：**
```bash
# 清理旧的构建缓存
cd build
rm -f CMakeCache.txt
rm -rf CMakeFiles/

# 重新配置
cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DMOTOR_SDK_ENABLE_DDS=ON \
    -DCMAKE_PREFIX_PATH=$HOME/.local/lyenbot_deps
```

**错误 3：** `include could not find requested file: .../idlcxx/Generate.cmake`

**解决：**
```bash
# 创建缺失的 Generate.cmake 文件
mkdir -p ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/idlcxx
cat > ~/.local/lyenbot_deps/lib/cmake/CycloneDDS-CXX/idlcxx/Generate.cmake << 'EOF'
# Generate.cmake placeholder
message(STATUS "CycloneDDS-CXX idlcxx module loaded")
EOF
```

**错误 4：** `Imported target "CycloneDDS-CXX::ddscxx" includes non-existent path .../include/ddscxx`

**解决：**
```bash
# 复制头文件到正确位置
mkdir -p ~/.local/lyenbot_deps/include/ddscxx
# 如果使用项目目录中的库，复制头文件：
cp -r /path/to/lyenbot_sdk/build_deps/cyclonedds-cxx/src/ddscxx/include/* ~/.local/lyenbot_deps/include/ddscxx/
```

### 5. 节点启动问题

**错误 1：** 服务器启动失败，出现段错误或 "Network is down" 错误

**原因：** CAN 接口未启动或处于 DOWN 状态

**解决：**
```bash
# 检查 CAN 接口状态
ip link show can0

# 如果状态为 DOWN，启动 CAN 接口
sudo ip link set can0 up

# 验证状态（应该显示 state UP）
ip link show can0

# 然后重新启动服务器
cd ~/lyenbot_sdk
export LD_LIBRARY_PATH=$HOME/.local/lyenbot_deps/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0
./run_sdk_server.sh
```

**错误 2：** `[lyenbot_sdk] ERROR: can rx error bus=0 err=read error: Network is down`

**解决：** 同上，确保 CAN 接口处于 UP 状态

**错误 3：** CycloneDDS-CXX 网络克隆失败

**错误信息：** `fatal: 无法访问 'https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git/'` 或 `error: RPC 失败`

**解决：** 使用项目目录中已有的编译好的库（见 [依赖安装 - CycloneDDS-CXX](#23-编译安装-cyclonedds-cxx-c) 的方法 2）

### 6. Python / ROS2 `lyenbot_sdk` 模块

**错误：** `ModuleNotFoundError: No module named 'lyenbot_sdk'`

本仓库根目录下有由 IDL 生成的 Python 包目录 **`lyenbot_sdk/`**（与 C++ 工程并列）。使用前需安装 **Cyclone DDS 的 Python 绑定**（`pip install cyclonedds` 或发行版提供的包），并设置：

```bash
cd ~/lyenbot_sdk
export PYTHONPATH="$(pwd):${PYTHONPATH:-}"
python3 -c "from lyenbot_sdk.msg.dds_ import LowCmd_, LowState_; print('OK')"
```

ROS2 colcon 工作空间不在本仓库必选内容中；若需要 `ros2_ws`，请自行创建工作空间并编写 `package.xml`/`setup.cfg`。

---

## 快速部署脚本

仓库根目录已提供 **`deploy.sh`**（与上文步骤等价：系统依赖、CycloneDDS、CycloneDDS-CXX、`cmake` 编译、从 `config/lyenbot_sdk.yaml.example` 生成默认配置、可选写入 `~/.bashrc`、为启动脚本加执行权限）。

在**克隆后的仓库根目录**执行：

```bash
cd ~/lyenbot_sdk   # 或你的实际路径
chmod +x deploy.sh
./deploy.sh
```

手动编译时务必带上 **`CMAKE_PREFIX_PATH`** 与 **`PATH`（含 `idlc`）**，与 `deploy.sh` 中一致。

---

## 部署检查清单

- [ ] 系统依赖已安装
- [ ] CycloneDDS (C) 已编译安装
- [ ] CycloneDDS-CXX 已编译安装
- [ ] 项目已编译成功
- [ ] 环境变量已设置（LD_LIBRARY_PATH, ROS_DOMAIN_ID）
- [ ] 配置文件已创建并编辑（config/lyenbot_sdk.yaml）
- [ ] CAN 接口已配置并启动（状态为 UP，使用 `ip link show can0` 检查）
- [ ] 三个节点可执行文件存在
- [ ] 服务器节点可以启动
- [ ] 命令发布器可以运行
- [ ] 状态订阅器可以运行
- [ ] 节点之间可以通信

---

## 联系支持

如遇问题，可查阅仓库内文档：

- `doc/SDK.md` — SDK 与 DDS 行为说明
- `doc/CAN.md` — CAN 与调试说明
- `config/FORMAT.md` — 配置文件字段说明
- `example/monitor_node/dds_cpp/` — 独立 DDS 监控示例（`dds_monitor.cpp`，需单独 CMake 或自行集成编译）
