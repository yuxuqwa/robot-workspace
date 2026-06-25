# Lyenbot SDK 框架详细分析

## 一、SDK 整体框架概述

### 1.1 架构设计理念

Lyenbot SDK 是一个**多线程、实时性强的电机控制服务器**，采用以下核心设计理念：

- **分层架构**：清晰的层次划分，职责分离
- **线程隔离**：不同功能模块运行在独立线程，避免相互干扰
- **细粒度锁**：每个电机槽位（slot）独立互斥锁，避免35路电机互相阻塞
- **快照机制**：读操作使用快照拷贝，缩短持锁时间，保证实时性

### 1.2 整体架构图

```
┌─────────────────────────────────────────────────────────────┐
│                     主程序 (main.cpp)                        │
│  - 配置加载 (YAML)                                           │
│  - 信号处理 (SIGINT/SIGTERM)                                 │
│  - 生命周期管理                                               │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       ▼
┌─────────────────────────────────────────────────────────────┐
│              MotorRuntime (核心运行时)                        │
│  ┌──────────────────────────────────────────────────────┐   │
│  │  SharedData (共享数据层)                               │   │
│  │  - 命令缓存 (CmdCache[35])                            │   │
│  │  - 状态缓存 (StateCache[35])                          │   │
│  │  - Slot映射 (SlotMapping)                             │   │
│  │  - 线程安全的读写接口                                   │   │
│  └──────────────────────────────────────────────────────┘   │
│                                                              │
│  ┌──────────────────┐  ┌──────────────────┐                  │
│  │   DdsBridge      │  │   CAN 通信层      │                  │
│  │  (DDS桥接)        │  │  (can_io/proto) │                  │
│  └──────────────────┘  └──────────────────┘                  │
└─────────────────────────────────────────────────────────────┘
```

### 1.3 核心组件

#### 1.3.1 **MotorRuntime** (`src/motor/motor_runtime.cpp`)
- **职责**：统一管理所有运行时资源
- **功能**：
  - 初始化 CAN 总线（SocketCAN）
  - 初始化 DDS 桥接
  - 管理线程生命周期
  - 协调 CAN 和 DDS 之间的数据流

#### 1.3.2 **SharedData** (`src/shared_data.cpp`)
- **职责**：线程安全的数据共享层
- **设计特点**：
  - **细粒度锁**：每个 slot（电机槽位）独立互斥锁，避免 35 路电机互相阻塞
  - **快照机制**：读操作使用快照拷贝，缩短持锁时间
  - **双向索引**：slot ↔ (bus, can_id) 快速映射

#### 1.3.3 **DdsBridge** (`src/dds/dds_io.cpp`)
- **职责**：DDS 通信桥接
- **功能**：
  - 接收外部控制命令 (`LowCmd`)
  - 发布电机状态 (`LowState`)

#### 1.3.4 **CAN 通信层**
- **can_io**：SocketCAN 底层 I/O
- **can_protocol**：CAN 协议编解码

### 1.4 线程架构

SDK 采用**固定线程模型**，共 **10 个业务线程**：

```
主线程
├── DDS 命令接收线程 (CmdRxLoop)      [1个]
├── DDS 状态发布线程 (StateTxLoop)     [1个]
└── CAN 总线线程组 (每条总线2个)
    ├── CAN 接收线程 (BusRxLoop)      [4个，每总线1个]
    └── CAN 控制线程 (BusTickLoop200Hz)[4个，每总线1个]
```

**线程职责分工**：
- **DDS 命令接收线程**：从 DDS 读取 `LowCmd`，更新命令缓存
- **DDS 状态发布线程**：从共享缓存快照状态，发布 `LowState`
- **CAN 接收线程**：接收 CAN 帧，解码后更新状态缓存
- **CAN 控制线程**：200Hz 定时循环，读取命令缓存，发送 CAN 控制帧

### 1.5 数据流向

```
外部控制节点
    │
    │ DDS LowCmd
    ▼
┌─────────────────┐
│  DdsBridge       │ CmdRxLoop 线程
│  (命令接收)      │
└────────┬─────────┘
         │ UpdateCmd()
         ▼
┌─────────────────┐
│  SharedData     │ 命令缓存 (CmdCache[35])
│  (共享数据层)    │
└────────┬─────────┘
         │ GetCmdSnapshot()
         ▼
┌─────────────────┐
│  MotorRuntime   │ BusTickLoop200Hz 线程
│  (CAN控制)      │ - 200Hz 位置控制 (0x35)
│                 │ - 使能切换 (0x30)
│                 │ - 50Hz 辅助查询 (0x12/0x15)
└────────┬─────────┘
         │ CAN 总线
         ▼
    电机硬件
         │ CAN 反馈
         ▼
┌─────────────────┐
│  MotorRuntime   │ BusRxLoop 线程
│  (CAN接收)      │ - 0x10: 位置/速度/力矩
│                 │ - 0x12: 电压/电流
│                 │ - 0x15: 温度
│                 │ - 0x11: 故障位
└────────┬─────────┘
         │ UpdateFrom0x10/0x12/0x15()
         ▼
┌─────────────────┐
│  SharedData     │ 状态缓存 (StateCache[35])
│  (共享数据层)    │
└────────┬─────────┘
         │ SnapshotLowState()
         ▼
┌─────────────────┐
│  DdsBridge      │ StateTxLoop 线程
│  (状态发布)      │ - 200Hz 发布 LowState
└────────┬─────────┘
         │ DDS LowState
         ▼
    外部监控节点
```

---

## 二、State Publisher 详细分析

### 2.1 概述

`StateTxLoop` 是 DDS 状态发布的核心线程，负责将电机状态以固定频率发布到 DDS 网络。

**位置**：`src/dds/dds_io.cpp:115-142`

### 2.2 实现细节

#### 2.2.1 线程启动

```cpp
void DdsBridge::Start() {
  stop_.store(false);
  // 两个专用线程：命令接收 + 状态发布
  rx_th_ = std::thread(&DdsBridge::CmdRxLoop, this);
  tx_th_ = std::thread(&DdsBridge::StateTxLoop, this);  // ← 状态发布线程
}
```

**关键点**：
- 独立线程运行，与命令接收线程隔离
- 使用 `std::atomic<bool> stop_` 控制线程退出

#### 2.2.2 核心循环逻辑

```cpp
void DdsBridge::StateTxLoop() {
#if MOTOR_SDK_ENABLE_DDS
  // DDS 状态发布线程启动
  DdsContext ctx(cfg_);  // ← 每个线程独立持有 DDS 实体
  const int control_hz = std::max(1, timing_.control_hz);  // 默认 200Hz
  const auto period = std::chrono::microseconds(1000000 / control_hz);
  uint32_t tick = 0;
  
  while (!stop_.load()) {
    const auto t0 = std::chrono::steady_clock::now();
    
    // 1. 组装 LowState 快照
    dds_types::LowState msg;
    shared_->SnapshotLowState(&msg);  // ← 从共享缓存快照状态
    
    // 2. 设置 tick 计数器
    msg.tick(++tick);
    
    // 3. 计算 CRC32（可选）
    if (cfg_.use_crc32) {
      msg.crc(crc32_unitree::ComputeLowState(msg));
    } else {
      msg.crc(0);
    }
    
    // 4. 发布到 DDS
    ctx.writer.write(msg);
    
    // 5. 精确周期控制
    SleepUntil(t0 + period);
  }
#endif
}
```

**执行流程**：
1. **初始化 DDS 上下文**：每个线程独立创建 DDS 实体
2. **计算发布周期**：根据配置的 `control_hz`（默认200Hz）计算周期
3. **状态快照**：从 `SharedData` 快照所有35路电机状态
4. **设置元数据**：设置 tick 计数器和 CRC32 校验
5. **发布消息**：通过 DDS DataWriter 发布
6. **精确周期控制**：使用 `SleepUntil` 保证精确的发布频率

### 2.3 关键设计特点

#### 2.3.1 **线程独立的 DDS 上下文**

```cpp
struct DdsContext {
  dds::domain::DomainParticipant participant;
  dds::pub::Publisher publisher;
  dds::sub::Subscriber subscriber;
  dds::topic::Topic<dds_types::LowCmd> cmd_topic;
  dds::topic::Topic<dds_types::LowState> state_topic;
  dds::sub::DataReader<dds_types::LowCmd> reader;
  dds::pub::DataWriter<dds_types::LowState> writer;  // ← 状态发布使用

  explicit DdsContext(const DdsConfig &cfg)
      : participant(cfg.domain_id),
        publisher(participant),
        subscriber(participant),
        cmd_topic(participant, cfg.cmd_topic),
        state_topic(participant, cfg.state_topic),
        reader(subscriber, cmd_topic),
        writer(publisher, state_topic) {}
};
```

**设计原因**：
- DDS 对象**不是线程安全的**，每个线程必须独立持有实体
- 避免跨线程访问导致的竞态条件

#### 2.3.2 **状态快照机制**

`SnapshotLowState` 函数负责从共享缓存中快照所有电机状态：

```cpp
void SharedData::SnapshotLowState(dds_types::LowState *out) const {
  *out = dds_types::LowState();  // 清零所有字段
  
  auto &states = out->motor_state();
  for (int slot = 0; slot < kSlotCount; ++slot) {
    // 逐 slot 加锁，避免长时间持锁
    std::lock_guard<std::mutex> lock(slot_mu_[slot]);
    auto &dst = states[slot];
    
    // 填充电机状态
    dst.mode(cmd_cache_[slot].mode);  // 模式来自命令缓存
    dst.q(state_cache_[slot].q);      // 位置
    dst.dq(state_cache_[slot].dq);     // 速度
    dst.tau_est(state_cache_[slot].tau);  // 力矩
    dst.vol(state_cache_[slot].vol);   // 电压
    // ... 其他字段
  }
}
```

**设计优势**：
- **细粒度锁**：逐个 slot 加锁，避免长时间持锁
- **快照拷贝**：读操作使用快照，保证数据一致性
- **最小化阻塞**：DDS 发布线程不会长时间阻塞 CAN 接收线程

#### 2.3.3 **CRC32 校验**

```cpp
if (cfg_.use_crc32) {
  msg.crc(crc32_unitree::ComputeLowState(msg));
} else {
  msg.crc(0);
}
```

- **可选校验**：通过配置 `use_crc32` 控制是否启用
- **数据完整性**：确保消息在传输过程中未被篡改
- **Unitree 兼容**：使用 Unitree 标准的 CRC32 算法

#### 2.3.4 **精确周期控制**

```cpp
const auto t0 = std::chrono::steady_clock::now();
// ... 处理逻辑 ...
SleepUntil(t0 + period);
```

- **时间确定性**：使用 `SleepUntil` 保证精确的发布周期
- **避免漂移**：基于绝对时间而非相对延迟
- **实时性保证**：确保 200Hz 的稳定发布频率

### 2.4 状态消息结构

`LowState` 消息结构（定义在 `idl/lyenbot_lowlevel.idl`）：

```idl
struct LowState_ {
  uint32 version[2];
  uint8 mode_pr;
  uint8 mode_machine;
  uint32 tick;
  IMUState_ imu_state;
  MotorState_ motor_state[35];  // 35路电机状态
  uint8 wireless_remote[40];
  uint32 reserve[4];
  uint32 crc;
};
```

每个 `MotorState_` 包含：
- `mode`: 电机模式
- `q`, `dq`, `ddq`: 位置、速度、加速度
- `tau_est`: 估计力矩
- `temperature[2]`: 电机温度和MOS温度
- `vol`: 电压
- `motorstate`: 故障位
- `reserve[4]`: 保留字段（用于诊断标志）

---

## 三、DDS 通信框架详细分析

### 3.1 DDS 架构概述

SDK 使用 **CycloneDDS** 作为 DDS 实现，采用标准的 DDS 发布-订阅模式。

### 3.2 DDS 实体层次结构

```
DomainParticipant (域参与者)
├── Publisher (发布者)
│   └── DataWriter<LowState> (状态发布)
└── Subscriber (订阅者)
    └── DataReader<LowCmd> (命令接收)
```

### 3.3 DDS 配置

#### 3.3.1 配置结构

```cpp
struct DdsConfig {
  int domain_id = 0;                    // DDS 域ID
  std::string cmd_topic = "rt/low_cmd";  // 命令话题
  std::string state_topic = "rt/low_state";  // 状态话题
  bool use_crc32 = true;                 // 是否使用CRC32校验
};
```

#### 3.3.2 配置文件示例

```yaml
dds:
  domain_id: 0
  cmd_topic: "rt/low_cmd"
  state_topic: "rt/low_state"
  use_crc32: true  # 可选，默认启用
```

### 3.4 DDS 初始化流程

#### 3.4.1 初始化步骤

```cpp
bool DdsBridge::Init(const DdsConfig &cfg, const SafetyConfig &timing, 
                     SharedData *shared, std::string *err) {
  cfg_ = cfg;
  timing_ = timing;
  shared_ = shared;
  return true;
}
```

**注意**：实际的 DDS 实体创建在**线程启动时**进行，而不是在 `Init` 阶段。这样设计的原因是：
- DDS 对象不是线程安全的
- 每个线程需要独立持有 DDS 实体

#### 3.4.2 DDS 上下文创建

```cpp
struct DdsContext {
  dds::domain::DomainParticipant participant;
  dds::pub::Publisher publisher;
  dds::sub::Subscriber subscriber;
  dds::topic::Topic<dds_types::LowCmd> cmd_topic;
  dds::topic::Topic<dds_types::LowState> state_topic;
  dds::sub::DataReader<dds_types::LowCmd> reader;
  dds::pub::DataWriter<dds_types::LowState> writer;

  explicit DdsContext(const DdsConfig &cfg)
      : participant(cfg.domain_id),           // 1. 创建域参与者
        publisher(participant),               // 2. 创建发布者
        subscriber(participant),              // 3. 创建订阅者
        cmd_topic(participant, cfg.cmd_topic),      // 4. 创建命令话题
        state_topic(participant, cfg.state_topic),  // 5. 创建状态话题
        reader(subscriber, cmd_topic),         // 6. 创建命令读取器
        writer(publisher, state_topic) {}     // 7. 创建状态写入器
};
```

**创建顺序**：
1. **DomainParticipant**：加入指定的 DDS 域
2. **Publisher/Subscriber**：创建发布者和订阅者
3. **Topic**：定义话题（类型和名称）
4. **DataReader/DataWriter**：创建数据读写器

### 3.5 命令接收流程 (CmdRxLoop)

```cpp
void DdsBridge::CmdRxLoop() {
  DdsContext ctx(cfg_);  // 独立 DDS 上下文
  uint64_t bad_crc_count = 0;
  
  while (!stop_.load()) {
    auto samples = ctx.reader.take();  // 非阻塞读取
    for (const auto &sample : samples) {
      if (!sample.info().valid()) {
        continue;
      }
      const auto &msg = sample.data();
      
      // CRC32 校验
      if (cfg_.use_crc32) {
        const uint32_t crc = crc32_unitree::ComputeLowCmd(msg);
        if (crc != msg.crc()) {
          ++bad_crc_count;
          continue;  // 丢弃校验失败的报文
        }
      }

      // 更新命令缓存
      const uint64_t now = NowNs();
      for (int slot = 0; slot < kSlotCount; ++slot) {
        const auto &cmd = msg.motor_cmd()[slot];
        shared_->UpdateCmd(slot, cmd, now);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}
```

**关键特点**：
- **非阻塞读取**：使用 `take()` 方法，立即返回可用数据
- **CRC32 校验**：可选的数据完整性校验
- **批量更新**：一次性更新所有35路电机命令
- **时间戳记录**：记录命令接收时间，用于超时检测

### 3.6 状态发布流程 (StateTxLoop)

```cpp
void DdsBridge::StateTxLoop() {
  DdsContext ctx(cfg_);
  const int control_hz = std::max(1, timing_.control_hz);
  const auto period = std::chrono::microseconds(1000000 / control_hz);
  uint32_t tick = 0;
  
  while (!stop_.load()) {
    const auto t0 = std::chrono::steady_clock::now();
    
    // 1. 快照状态
    dds_types::LowState msg;
    shared_->SnapshotLowState(&msg);
    
    // 2. 设置元数据
    msg.tick(++tick);
    
    // 3. 计算 CRC32
    if (cfg_.use_crc32) {
      msg.crc(crc32_unitree::ComputeLowState(msg));
    }
    
    // 4. 发布
    ctx.writer.write(msg);
    
    // 5. 精确周期控制
    SleepUntil(t0 + period);
  }
}
```

**关键特点**：
- **固定频率发布**：默认 200Hz，可配置
- **状态快照**：从共享缓存快照所有状态
- **精确周期**：使用 `SleepUntil` 保证时间确定性
- **CRC32 校验**：可选的数据完整性保护

### 3.7 DDS 消息类型定义

#### 3.7.1 IDL 定义

消息类型在 `idl/lyenbot_lowlevel.idl` 中定义：

```idl
module lyenbot_sdk {
  module msg {
    module dds_ {
      // 电机命令
      @topic
      struct MotorCmd_ {
        uint8 mode;
        float q;
        float dq;
        float tau;
        float kp;
        float kd;
        uint32 reserve[3];
      };

      // 电机状态
      @topic
      struct MotorState_ {
        uint8 mode;
        float q;
        float dq;
        float ddq;
        float tau_est;
        float q_raw;
        float dq_raw;
        float ddq_raw;
        int16 temperature[2];
        uint32 sensor[2];
        float vol;
        uint32 motorstate;
        uint32 reserve[4];
      };

      // 低层命令（包含35路电机）
      @topic
      struct LowCmd_ {
        uint8 mode_pr;
        uint8 mode_machine;
        MotorCmd_ motor_cmd[35];
        uint32 reserve[4];
        uint32 crc;
      };

      // 低层状态（包含35路电机）
      @topic
      struct LowState_ {
        uint32 version[2];
        uint8 mode_pr;
        uint8 mode_machine;
        uint32 tick;
        IMUState_ imu_state;
        MotorState_ motor_state[35];
        uint8 wireless_remote[40];
        uint32 reserve[4];
        uint32 crc;
      };
    };
  };
};
```

#### 3.7.2 C++ 类型映射

通过 `include/lyenbot_sdk/dds_types.hpp` 映射到 C++ 类型：

```cpp
namespace lyenbot_sdk {
namespace dds_types {
  using MotorCmd = ::lyenbot_sdk::msg::dds_::MotorCmd_;
  using MotorState = ::lyenbot_sdk::msg::dds_::MotorState_;
  using LowCmd = ::lyenbot_sdk::msg::dds_::LowCmd_;
  using LowState = ::lyenbot_sdk::msg::dds_::LowState_;
}  // namespace dds_types
}  // namespace lyenbot_sdk
```

### 3.8 DDS 线程安全设计

#### 3.8.1 问题背景

DDS 对象（如 `DataWriter`、`DataReader`）**不是线程安全的**，不能跨线程访问。

#### 3.8.2 解决方案

**每个线程独立持有 DDS 实体**：

```cpp
void DdsBridge::Start() {
  stop_.store(false);
  rx_th_ = std::thread(&DdsBridge::CmdRxLoop, this);  // 命令接收线程
  tx_th_ = std::thread(&DdsBridge::StateTxLoop, this); // 状态发布线程
}

void DdsBridge::CmdRxLoop() {
  DdsContext ctx(cfg_);  // ← 命令接收线程的独立上下文
  // ...
}

void DdsBridge::StateTxLoop() {
  DdsContext ctx(cfg_);  // ← 状态发布线程的独立上下文
  // ...
}
```

**优势**：
- **线程隔离**：每个线程拥有独立的 DDS 实体，避免竞态
- **无锁设计**：不需要额外的同步机制
- **性能优化**：避免跨线程访问的开销

### 3.9 DDS 与共享数据的交互

#### 3.9.1 命令接收 → 共享数据

```cpp
// DDS 接收线程
for (int slot = 0; slot < kSlotCount; ++slot) {
  const auto &cmd = msg.motor_cmd()[slot];
  shared_->UpdateCmd(slot, cmd, now);  // 写入命令缓存
}
```

#### 3.9.2 共享数据 → 状态发布

```cpp
// DDS 发布线程
dds_types::LowState msg;
shared_->SnapshotLowState(&msg);  // 快照状态缓存
ctx.writer.write(msg);
```

**数据流向**：
- **命令流**：DDS → SharedData → CAN
- **状态流**：CAN → SharedData → DDS

### 3.10 DDS QoS 配置

当前实现使用 CycloneDDS 的**默认 QoS 设置**。如果需要自定义 QoS，可以在 `DdsContext` 创建时配置：

```cpp
// 示例：配置可靠性和持久性
dds::pub::qos::DataWriterQos writer_qos;
writer_qos << dds::core::policy::Reliability::Reliable();
writer_qos << dds::core::policy::Durability::Volatile();
writer_qos << dds::core::policy::History::KeepLast(1);

dds::pub::DataWriter<dds_types::LowState> writer(publisher, state_topic, writer_qos);
```

**当前默认行为**：
- **可靠性**：Best Effort（尽力而为）
- **持久性**：Volatile（易失性）
- **历史深度**：Keep Last 1（只保留最新一条）

### 3.11 DDS 域隔离

通过 `domain_id` 实现不同应用之间的隔离：

```cpp
dds::domain::DomainParticipant participant(cfg.domain_id);
```

- **相同 domain_id**：可以互相通信
- **不同 domain_id**：完全隔离，互不可见
- **默认值**：0

### 3.12 错误处理

#### 3.12.1 CRC32 校验失败

```cpp
if (cfg_.use_crc32) {
  const uint32_t crc = crc32_unitree::ComputeLowCmd(msg);
  if (crc != msg.crc()) {
    ++bad_crc_count;
    // 每100次输出一次错误日志
    if (bad_crc_count % 100 == 1) {
      std::cerr << "[lyenbot_sdk] ERROR: dds cmd crc mismatch" << std::endl;
    }
    continue;  // 丢弃校验失败的报文
  }
}
```

#### 3.12.2 DDS 异常处理

当前实现中，DDS 操作如果失败会抛出异常。建议在生产环境中添加异常捕获：

```cpp
try {
  ctx.writer.write(msg);
} catch (const dds::core::Exception &e) {
  std::cerr << "[lyenbot_sdk] DDS write error: " << e.what() << std::endl;
}
```

---

## 四、总结

### 4.1 SDK 框架特点

1. **分层清晰**：MotorRuntime → SharedData → DDS/CAN
2. **线程隔离**：不同功能模块独立线程运行
3. **细粒度锁**：每个 slot 独立锁，避免全局阻塞
4. **快照机制**：读操作使用快照，保证一致性

### 4.2 State Publisher 特点

1. **独立线程**：与命令接收线程隔离
2. **固定频率**：200Hz 精确发布
3. **状态快照**：从共享缓存快照所有状态
4. **CRC32 校验**：可选的数据完整性保护

### 4.3 DDS 通信框架特点

1. **标准 DDS**：使用 CycloneDDS 实现
2. **线程安全**：每个线程独立持有 DDS 实体
3. **发布-订阅**：命令订阅，状态发布
4. **域隔离**：通过 domain_id 实现应用隔离
5. **可选校验**：CRC32 数据完整性保护

### 4.4 性能优化

1. **批量操作**：命令批量更新，状态批量快照
2. **非阻塞读取**：命令接收使用 `take()` 非阻塞读取
3. **精确周期**：使用 `SleepUntil` 保证时间确定性
4. **细粒度锁**：最小化锁竞争，提升并发性能

---

**文档版本**：v1.0  
**最后更新**：2026-01-23
