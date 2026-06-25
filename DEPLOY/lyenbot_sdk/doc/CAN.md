# CAN 通信说明

文首 **[CAN 收发逻辑实现梳理](#can-收发逻辑实现梳理)** 按源码概括 SocketCAN **收/发全流程**、`BusTickLoop` 主循环与 **`SendBatch` / `SendOrdered`** 的差异；后半部分保留 **DDS → 共享缓存 → 使能/模式** 的分步说明以便对照。

以下实现均以仓库中 `src/motor/motor_runtime.cpp`、`src/motor/can_io.cpp`、`src/motor/can_protocol.cpp` 为准（主发送循环函数名为 **`MotorRuntime::BusTickLoop`**，频率由配置 **`safety.control_hz`** 决定，默认 200Hz）。

---

## CAN 收发逻辑实现梳理

### 1. 涉及模块与职责

| 模块 | 路径 | 职责 |
|------|------|------|
| **`can_protocol`** | `src/motor/can_protocol.cpp`、`include/lyenbot_sdk/motor/can_protocol.hpp` | 将逻辑地址/载荷封装成 `struct can_frame`，或从原始帧解码 `cmd`/`addr` 并解析 `float`、`uint32` 等 |
| **`can_io`** | `src/motor/can_io.cpp` | SocketCAN：**打开套接字**、可选 **ip link 配置**、**读一帧**、**两种批量写策略** |
| **`MotorRuntime`** | `src/motor/motor_runtime.cpp` | 每个 CAN 口各 **1 个接收线程** + **1 个 Tick 发送线程**；组装每周期待发队列并下发 |
| **命令入口**（非 CAN 层） | `src/dds/dds_io.cpp` | DDS `LowCmd` → `SharedData::UpdateCmd`，由 Tick 线程**异步**读出 |

Motor 指令**不直接在 DDS 线程里写 CAN**，而是由 `BusTickLoop` 读取 `MotorCmdSnapshot` 后编码发送。

---

### 2. 初始化阶段（`MotorRuntime::Init`）

对每个在配置里**已启用**的 `can_buses[]`：

1. **`can_io::SetupInterface`**：`auto_setup: true` 且具备权限时依次执行 `ip link set … down`、`type can bitrate`、`txqueuelen`、`up`。`auto_setup: false` 或非 root（无 CAP_NET_ADMIN）时跳过或仅告警，假定用户已手动把接口拉起。
2. **`can_io::OpenSocket`**：`socket(PF_CAN, SOCK_RAW, CAN_RAW)`，`ioctl(SIOCGIFINDEX)`，`bind` 到对应接口。
3. **`can_io::SetSocketOptions`**：若配置了 `sndbuf_bytes`/`rcvbuf_bytes` 则 `setsockopt`。

随后 **`PerformMotorChecks`**：为每条总线短暂启动 **`BusRxLoop`**（与运行期同名逻辑），再通过 **`can_io::SendBatch`** 发送读寄存器帧（如 `EncodeRead(can_id, 0x10)`），依赖 RX 写入共享状态做启动校验；结束前 `stop_=true` 并 **join** 这些 RX 线程。  
通过校验后，`Start()` 中会再次为每条总线启动 **持久的** `BusRxLoop` + `BusTickLoop`。

---

### 3. CAN 接收路径（`BusRxLoop`）

每条总线**独立线程**循环：

1. **`can_io::ReadFrame(fd, …)`**  
   - 内部 **`poll`** 超时 **100 ms**。  
   - 成功则用 **`read(fd, …, sizeof(can_frame))`** 读出一帧。
2. **`can_protocol::Decode`**：取 **11-bit 标准 ID**、`data[0]` 为 **`cmd`**、`data[1]` 为 **`addr`**。
3. **`SharedData::FindSlot(bus_index, can_id)`** 映射到 `slot`；未映射则丢弃。
4. **`HandleDecodedFrame`** 按 **`addr`** 分发并更新共享缓存：
   - **0x10**：主反馈 `q,dq,tau`（位置/速度/力矩估算）→ DDS `LowState` 主要来源。
   - **0x11**：故障位。
   - **0x12 / 0x15**：电压电流、电机与 MOS 温度等辅助量。
   - **0x17 / 0x18**：高/低编码器（辅助读请求的回包）。
   - **0x01–0x07**：版本与 verify 信息（读请求回包或上电上报，依电机固件）。
   - **0x19**：输出端位置解析后写入 `SharedData`。

运行期 DDS 另一侧由 **`DdsBridge::StateTxLoop`** 从 `SharedData` 取样组包，本节不展开。

---

### 4. 协议封装要点（`can_protocol`）

- **通用格式**：`data[0]` = 命令字节，`data[1]` = 寄存器地址，其后为载荷。  
  - **`EncodeWrite*`**：**CMD = 0x01**（常规写），`can_dlc = 2 + sizeof(载荷)`。  
  - **`EncodeFastWrite*`**：**CMD = 0x05**（快写）。  
  - **`EncodeRead`**：**CMD = 0x03**，仅地址，DLC = 2。  
- 浮点小端：**`EncodeWriteF32` / `EncodeFastWriteF32`** 等对 `float` 使用 `memcpy` 按 IEEE754 字节序写入 CAN 数据区。
- **`Decode`** 仅负责提取 `cmd/addr` 与拷贝 8 字节；具体语义由 **`Parse0x10`**、**`Parse0x19`** 等解析。

---

### 5. 发送：`SendBatch` 与 `SendOrdered`（`can_io.cpp`）

| 函数 | 行为 | 主要调用场景 |
|------|------|----------------|
| **`SendOrdered`** | 严格按 **`std::vector<can_frame>` 顺序**依次 `write`，帧间无额外调度 | **`BusTickLoop` 每一轮发往总线的队列** |
| **`SendBatch`** | 按 **CAN ID 分组**；多电机时 **按“轮次”交错**发送（所有电机的第 N 帧先跑一轮），减小同一 ID 连续突发；若**整场只有单个电机 ID**且多帧，**相邻帧之间 `sleep 1 ms`** | **启动自检**等对少量帧的简单批量下发 |

运行时主控制通路以 **`SendOrdered`** 为准；文档前面“使能流程”小节里若写“直接逐帧 write”且无分组描述，请以 **`SendBatch` 的实现**为准用于自检路径。

---

### 6. 主发送循环：`BusTickLoop`

每个启用的 **`bus_index`** 一个线程，周期 **`tick_period = 1e6 / control_hz` 微秒**。单周期内逻辑可概括为五步。

#### 6.1 构建各 slot 的 `pending[slot]`（主帧 + 辅助帧列表）

- 从 **`SharedData::GetCmdSnapshot`** 取 DDS 下发的命令与时间戳 **`ts_ns`**。  
- **`cmd_timeout_ms`**：`now - ts_ns` 超阈值则判定超时，设置 **`kFlagCmdTimeout`**，本周期对该 slot **主帧为 `EncodeFastWriteU8(…, 0x30, 0)`（失能）**，并 **`SetEnableSent(slot, false)`**，不再走正常控制。
- **`kp_kd_phase`（线程局部静态）**：在 **`GetCmdSnapshot`** 之后、 **`desired_enable`** 分支之前，若 **`kp_kd_phase==1`** 且 **`kp`/`kd` 与 `last_sent_*` 不完全一致**，则本 tick 主帧先发 **`EncodeWriteF32(…, 0x48, kp)`**（`phase→2`）；若 **`phase==2`** 则发 **`0x49` 写 kd** 后回到 **`phase==1`**。两帧均使用 **CMD 0x01** 的 **`EncodeWriteF32`**。该逻辑与后文“使能 steady 只发 0x35”并存：当需要更新 kp/kd 时会**优先占用**本 tick 的主帧通道。
- **`desired_enable = (cmd.mode == 1)`**：  
  - **失能**：主帧 **`0x05` 快写到 0x30 = 0**（与超时路径相同策略类）。  
  - **刚从失能变为使能（`desired_enable != last_enable_sent`）**：  
    - 置 **`transition_tick[slot]=true`**。  
    - **本 tick 主帧仅为 `EncodeFastWriteU8(…, 0x30, 1)`**。  
    - 读取当前 **`SharedData`** 中的位置作为 **`hold_q`**，在未收到新 **`cmd.seq`** 前，`0x35` 使用该保持值，避免与使能瞬时混叠。  
    - **`SetEnableSent(slot, true)`**。  
    - **同一 tick 内不在主帧发 0x31**；PD 模式由下文**辅助帧**在稳定使能后下发（见下）。  
  - **已使能且无切换**：主帧 **`EncodeFastWriteF32(…, 0x35, q)`**，`q` 经 **`Clamp(q_min,q_max)`**，并对越限按需节流告警。

辅助数据是否参与由 **`safety.enable_aux`** 决定；每个 slot 的 **`allow_aux`** 在需要读反馈的周期一般为 true。

#### 6.2 诊断标志

根据 **`SharedData` 中主/辅反馈的最后时间**，与 **`state_timeout_ms`** 比较，刷新 **`kFlagStaleMain`**、**`kFlagStaleAux`**。

#### 6.3 辅助帧分配（可选）

若 **`enable_aux`**：在 **每个 slot 上轮流维护 6 类“候选”**：`0x30=1`、`0x31`、读 **0x12、0x15、0x17、0x18**。  
它们在 **`sync_ticks`（`aux_data_sync_ticks`）个主周期**内均匀分摊：**本 tick 应发送的辅助条数 ≈ `(slot 数 × 6) / sync_ticks`**（带余数分配）。  

- **`transition_tick` 为 true**：**不通过辅助通道再发 0x30/0x31**，避免与刚发的主帧使能抖动重复。  
- **稳定使能**时辅助可发 **`0x30=1`、`0x31=5`（源码中为 PD 模式值，非 0x04）** 及周期性读寄存器帧。  
- 同一 slot 相邻辅助下发需满足 **`kAuxMinGapNs = tick_period_ns`**（与主周期对齐的最小间隔），通过 **`last_aux_ts`** 节流。

全局 **`aux_cursor_`** 在总线上轮转 slot×6 的命令类型，兼顾“同一 tick 不同电机优先”再“允许同 tick 补课”。

#### 6.4 多轮 **`SendOrdered`**

将 `pending` 压成多轮发送：  

- **每一轮**：对每个 slot **最多选一帧**——**优先待发主帧**（`has_main`），否则取 **aux_list 队首**。  
- 将该轮得到的 `frames` **按 slot 顺序**交给 **`SendOrdered`** 一次性写出。  
- 每轮后 **`sleep`** **`round_delay_us`**（若更接近本 tick **`deadline` 则缩短**），直至本 tick **`deadline`**；若超时仍有积压，打印 **tick overrun** 并**丢弃本轮剩余 pending**。

因此单 tick 总线负载受 **`control_hz`、`round_delay_us`、slot 数量与辅助配额**共同约束。

#### 6.5 对齐下一 tick

末尾 **`SleepUntil(t0 + tick_period)`**，保证平均控制频率。

---

### 7. 与 DDS 的配合（仅作链路提示）

**`DdsBridge::CmdRxLoop`**：`take()` `LowCmd` → 校验 CRC（可配）→ **`SharedData::UpdateCmd`**。  
踝关节并联等场景下，`dds_io.cpp` 可能对部分 slot 的命令做缩放/并联逻辑后再写入 **`SharedData`**。**CAN 线程不解析 DDS**，只读快照。

---

### 8. 使能相关命令小结（与代码一致）

- **首次切入使能的那一 tick**：主路径只发 **`0x05, 0x30, 0x01`**。  
- **PD 模式 `0x31`**：在 **`enable_aux` 打开**且已稳定使能、且非 **`transition_tick`** 时，由**辅助帧**路径发送，源码值为 **`5`**（见 `motor_runtime.cpp` 辅助 `case 1`）。  
- **常态位置控制**：**`0x05` 快写 `0x35` + float 目标角度**。

以下章节保留并逐步与上述结论对齐的细节说明与时序示意。

---

## （原）使能命令发送流程详解

本节仍以 `0x05 0x30 0x01`（快写使能）、`0x31`（控制模式）等为例串联 DDS → 共享缓存 → CAN 的链路。**若与本页最上方「CAN 收发逻辑实现梳理」不一致，以梳理章节为准。**

## 命令格式说明

- **0x05 0x30 0x01**: 快写命令，地址 0x30，值 0x01（使能）
- **0x05 0x31 0x04**: 快写命令，地址 0x31，值 0x04（位置闭环模式）

## 完整执行流程

### 1. DDS 命令接收阶段 (`src/dds/dds_io.cpp`)

**线程**: `DdsBridge::CmdRxLoop()` (DDS 接收线程)

**执行步骤**:
```cpp
// 位置: src/dds/dds_io.cpp:71-124
void DdsBridge::CmdRxLoop() {
  while (!stop_.load()) {
    auto samples = ctx.reader.take();  // 从 DDS 读取 LowCmd 消息
    for (const auto &sample : samples) {
      const auto &msg = sample.data();

      // CRC32 校验（如果启用）
      if (cfg_.use_crc32) {
        if (crc != msg.crc()) continue;  // 校验失败则丢弃
      }

      // 更新每个 slot 的命令缓存
      const uint64_t now = NowNs();
      for (int slot = 0; slot < kSlotCount; ++slot) {
        const auto &cmd = msg.motor_cmd()[slot];
        shared_->UpdateCmd(slot, cmd, now);  // ← 关键：更新命令缓存
      }
    }
  }
}
```

**关键点**:
- DDS 线程接收 `LowCmd` 消息
- 调用 `SharedData::UpdateCmd()` 更新命令缓存
- **注意**: 此时只更新缓存，**不发送 CAN 命令**

---

### 2. 命令缓存更新 (`src/shared_data.cpp`)

**函数**: `SharedData::UpdateCmd()`

**执行步骤**:
```cpp
// 位置: src/shared_data.cpp:60-77
void SharedData::UpdateCmd(int slot, const dds_types::MotorCmd &cmd, uint64_t ts_ns) {
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);  // 单 slot 互斥锁
  auto &cache = cmd_cache_[slot];

  cache.has_cmd = true;
  cache.mode = cmd.mode();      // ← 关键：mode=1 表示使能
  cache.q = cmd.q();
  cache.dq = cmd.dq();
  cache.tau = cmd.tau();
  cache.kp = cmd.kp();
  cache.kd = cmd.kd();
  cache.last_ts_ns = ts_ns;      // 更新时间戳，用于超时检测
  cache.seq++;
  // 注意：last_enable_sent 不在这里更新，它在 CAN Tick 线程中更新
}
```

**关键点**:
- 更新 `cmd_cache_[slot].mode`（如果 `mode=1` 表示使能请求）
- **不更新** `last_enable_sent`（该字段记录"已发送到 CAN 的使能状态"）
- 使用单 slot 互斥锁，避免 35 路电机互相阻塞

---

### 3. CAN Tick 循环（`MotorRuntime::BusTickLoop`）

**线程**：每条已打开的 CAN 总线对应一个 **`BusTickLoop(bus_index)`**（源码约 `motor_runtime.cpp` 中 `BusTickLoop`）。

**与实际代码一致要点**：

- **周期**：由 **`cfg.timing().control_hz`**（即 `SdkConfig.safety.control_hz`）推导；默认 200Hz 时等价于 **5 ms/tick**。
- **发送出口**：先在每个 tick 内把各 slot 的待发内容放进 **`pending[slot].main` / `aux_list`**，再按轮次调用 **`can_io::SendOrdered`** 写出（**不是**将整个 tick 的合成列表一次性交给 `SendBatch`）。
- **命令超时**：与 **`cmd_timeout_ms`** 比较，超时则对本 slot 下发 **`EncodeFastWriteU8(can_id, 0x30, 0)`** 并清空使能发送状态。
- **使能从 0→1 的变化**：  
  - 本 tick **主帧仅有** **`0x05` 快写到 `0x30 = 1`**；  
  - **不写 `0x35`**（可能用 **`hold_q`** 保持瞬时位置语义）；  
  - **`0x31`（PD 模式）**一般在后续 tick、由 **`enable_aux` 打开的辅助帧调度**送出，源码中模式值为 **`5`**。
- **已使能稳态**：主帧通常为 **`EncodeFastWriteF32(…, 0x35, q)`**，`q` 经关节限幅。

完整的辅助帧轮转、`round_delay_us`、deadline、**`transition_tick`** 对 `0x31`/`0x30` 辅助路径的屏蔽等，请见前文 **[CAN 收发逻辑实现梳理](#can-收发逻辑实现梳理)** 第 6 节。

---

### 4. CAN 帧编码 (`src/motor/can_protocol.cpp`)

**函数**: `can_protocol::EncodeFastWriteU8()`

**执行步骤**:
```cpp
// 位置: src/motor/can_protocol.cpp:18-27
can_frame EncodeFastWriteU8(uint16_t can_id, uint8_t addr, uint8_t value) {
  can_frame frame{};
  frame.can_id = can_id;        // 例如: 0x001 (电机 CAN ID)
  frame.can_dlc = 3;            // 数据长度: 3 字节

  // 快写命令格式: CMD=0x05, ADDR, VALUE
  frame.data[0] = 0x05;         // ← 命令码：快写
  frame.data[1] = addr;        // ← 地址：0x30 (使能) 或 0x31 (模式)
  frame.data[2] = value;       // ← 值：0x01 (使能) 或 0x04 (位置闭环)

  return frame;
}
```

**生成的 CAN 帧示例**:
- **使能帧**: `can_id=电机 ID, dlc=3, data=[0x05, 0x30, 0x01]`
- **模式帧**: `EncodeFastWriteU8(..., 0x31, 5)` → `data=[0x05, 0x31, 0x05]`（**当前源码中 PD 模式为数值 5**；是否在本 tick、主帧抑或辅助帧发出，参见上文 **BusTickLoop** 描述）

---

### 5. CAN 发送 (`src/motor/can_io.cpp`)

**`SendOrdered(fd, frames, err)`**：对 `frames` **按向量顺序**逐帧 **`write`**；任一帧失败立即返回错误。**`BusTickLoop`** 每一轮使用该接口。

**`SendBatch(fd, frames, err)`**：将待发送队列按 **`can_id & 0x7FF`** 分组后，采用 **跨电机轮询**顺序发送（减小同一 ID 的连续burst）；若**仅有一个电机 ID**且该电机有多帧待发，则在**相邻帧之间 `sleep 1 ms`**。适用于 **`PerformMotorChecks`** 等自检路径。

二者均依赖 SocketCAN **`write(can_frame)`**。当前 `can_io.cpp` **不包含**对已发送寄存器地址的固定 `cout` 调试输出；若需在总线上对齐使能/`0x35`，建议使用 **`candump`** 或在此处自行加 TRACE。

---

## 时序图（与当前实现一致示意）

以下为 **`control_hz=200`**、`**enable_aux**` **开启**时的简化示意；**`0x31` 实际出现在后续 tick 的辅助调度中**，不会在“使能变化”同一主帧中与 `0x35` 混发。

```
时间轴（约 200Hz ⇒ 5ms/tick）
────────────────────────────────────────────────────────────────
Tick N-1:  [DDS] mode=0 → UpdateCmd → 快照 desired_enable=0
           [BusTickLoop] 主帧或超时路径维护 0x30=0 等（依阶段而定）

Tick N:    [DDS] mode=1 → UpdateCmd
           [BusTickLoop] enable_changed=true
                    → pending.main = EncodeFastWriteU8(can_id, 0x30, 1)
                    → transition_tick=true；本 tick 不写 0x35（可用 hold_q）
                    → SendOrdered（经多轮与 round_delay_us 写出）
           [后续某 tick，辅助轮转] EncodeFastWriteU8(can_id, 0x31, 5)（稳定使能后）

Tick M:    desired_enable==1 && !enable_changed && !hold 约束妨碍
           → pending.main = EncodeFastWriteF32(can_id, 0x35, q_clamped)
           → SendOrdered...
```

---

## 关键数据结构

### `CmdCache` (命令缓存)
```cpp
struct CmdCache {
  bool has_cmd = false;
  uint8_t mode = 0;              // 0=失能, 1=使能
  float q = 0.0f;
  // ...
  uint64_t last_ts_ns = 0;
  bool last_enable_sent = false;  // ← 关键：记录已发送到 CAN 的使能状态
};
```

### `MotorCmdSnapshot` (命令快照)
```cpp
struct MotorCmdSnapshot {
  bool has_cmd = false;
  uint8_t mode = 0;
  // ...
  uint64_t ts_ns = 0;
  bool last_enable_sent = false;  // ← 从 CmdCache 拷贝而来
};
```

---

## 重要设计决策

1. **使能边沿与稳态分离**：`enable_changed` 时主帧只发 **`0x30=1`**，并设 **`transition_tick`**；**`0x31`（PD）**在辅助调度、非切换 tick 中下发，减少与 **0x35** 的命令混叠。
2. **超时安全**：命令超时后主路径强制 **`0x30=0`**（失能）。
3. **hold_q**：刚使能的 tick 若没有新的 `cmd.seq`，**0x35** 先保持读回的位置，防止目标突变。
4. **线程分工**：DDS **`CmdRxLoop`** 仅写 **`SharedData`**；每条 CAN 总线 **`BusRxLoop`** 收帧更新状态；**`BusTickLoop`** 专心按周期 **`SendOrdered`**。
5. **共享数据锁粒度**：命令与状态更新以 slot 为单位加锁（见 **`shared_data`** 实现）。

---

## 调试建议

1. **`candump`** / **`cansend`**（`can-utils`）直接观察 **`can_id`/`dlc`/数据**是否与 `Encode*` 输出一致。
2. 运行期可关注 **`motor_runtime`** 中与 **限位告警**、**tick 超时丢弃（tick overrun）**、**CRC/DDS**（在 `dds_io`）相关的 **`std::cerr`** 日志。
3. 若需在应用内打印每一帧 Tx，需在 **`BusTickLoop`** 组装 `frames` 或 **`can_io::Send*`** 内自行增加调试输出（当前仓库 **`can_io` 默认为静默**）。
