# 配置文件格式说明

本文档说明配置文件格式，完全对齐参考文件：`参考文件/lyenbot参考/lyenbot_sdk/config/Motor_config.yaml`

## 配置文件结构

```yaml
can_buses:          # CAN 总线配置列表
motors:             # 电机配置列表
dds:                # DDS 配置
safety:             # 安全配置
```

## 1. can_buses（CAN 总线配置）

**参考文件格式**：只有 `name` 和 `bitrate`

```yaml
can_buses:
  - name: can0
    bitrate: 1000000
  - name: can1
    bitrate: 1000000
```

**字段说明**：
- `name` (必需): CAN 接口名称，如 `can0`, `can1`
- `bitrate` (必需): CAN 总线波特率，单位 bps

**扩展字段**（可选，不在参考文件中，已实现）：
- `enabled` (可选): 是否启用总线，默认 `true`
- `auto_setup` (可选): 是否自动执行 `ip link set` 命令，默认 `true`（调试时可设为 `false`）
- `txqueuelen` (可选): 发送队列长度，默认 `2000`
- `restart_ms` (可选): 重启延迟（毫秒），默认 `100`
- `sndbuf_bytes` (可选): 发送缓冲区大小（字节），默认 `0`（使用系统默认值）
- `rcvbuf_bytes` (可选): 接收缓冲区大小（字节），默认 `0`（使用系统默认值）

**示例**：
```yaml
can_buses:
  - name: can0
    bitrate: 1000000
    auto_setup: false  # 调试时禁用自动配置
```

## 2. motors（电机配置）

**参考文件格式**：必需字段包括 `slot_index`, `joint_name`, `bus`, `can_id`, `limits`, `verify`

```yaml
motors:
  - slot_index: 0
    joint_name: RHipPitch
    bus: can0
    can_id: 0x06
    limits: { q_min: -3.14, q_max: 3.14, dq_max: 30.0, tau_max: 60.0 }
    verify: { device_model: 0x0000, serial: 0x00000000, uid: 0x00000000, hw_version: 0x00000000, sw_version: 0x00000000, motor_model: 0x0000, bootloader_version: 0x00000000 }
```

### 必需字段

- `slot_index` (必需): 电机槽位索引，范围 [0, 34]
- `joint_name` (必需): 关节名称，如 `RHipPitch`, `RHipRoll`
- `bus` (必需): CAN 总线名称，必须在 `can_buses` 中定义
- `can_id` (必需): CAN ID，十六进制格式，如 `0x06`

### limits（关节限幅）

**参考文件格式**：对象格式

```yaml
limits: { q_min: -3.14, q_max: 3.14, dq_max: 30.0, tau_max: 60.0 }
```

**字段说明**：
- `q_min` (必需): 最小位置（弧度）
- `q_max` (必需): 最大位置（弧度）
- `dq_max` (必需): 最大速度（rad/s）
- `tau_max` (必需): 最大力矩（N·m）

### verify（设备验证）

**参考文件格式**：对象格式

```yaml
verify: { device_model: 0x0000, serial: 0x00000000, uid: 0x00000000, hw_version: 0x00000000, sw_version: 0x00000000, motor_model: 0x0000, bootloader_version: 0x00000000 }
```

**字段说明**（全部为十六进制）：
- `device_model` (必需): 设备型号
- `serial` (必需): 序列号
- `uid` (必需): 唯一标识符
- `hw_version` (必需): 硬件版本
- `sw_version` (必需): 软件版本
- `motor_model` (必需): 电机型号
- `bootloader_version` (必需): Bootloader 版本

## 3. dds（DDS 配置）

**参考文件格式**：只有 `domain_id`, `cmd_topic`, `state_topic`

```yaml
dds:
  domain_id: 0
  cmd_topic: rt/low_cmd
  state_topic: rt/low_state
```

**字段说明**：
- `domain_id` (必需): DDS Domain ID，默认 `0`
- `cmd_topic` (必需): 命令话题名称，默认 `rt/low_cmd`
- `state_topic` (必需): 状态话题名称，默认 `rt/low_state`

**扩展字段**（可选，不在参考文件中，已实现）：
- `use_crc32` (可选): 是否使用 CRC32 校验，默认 `true`

## 4. safety（安全配置）

**参考文件格式**：`cmd_timeout_ms`, `state_timeout_ms`, `control_hz`, `aux_query_hz`

**扩展字段**（可选，不在参考文件中，已实现）：
- `aux_data_sync_ticks` (可选): 辅助命令分摊周期（主控 tick 数），默认 `20`
- `round_delay_us` (可选): 每轮发送后的等待时间（微秒），默认 `500`

**示例**：
```yaml
dds:
  domain_id: 0
  cmd_topic: rt/low_cmd
  state_topic: rt/low_state
  use_crc32: true  # 启用 CRC32 校验
```

## 4. safety（安全配置）

**参考文件格式**：`cmd_timeout_ms`, `state_timeout_ms`, `control_hz`, `aux_query_hz`

```yaml
safety:
  cmd_timeout_ms: 30
  state_timeout_ms: 20
  control_hz: 200
  aux_query_hz: 50
```

**字段说明**：
- `cmd_timeout_ms` (必需): 命令超时时间（毫秒），默认 `30`
- `state_timeout_ms` (必需): 状态超时时间（毫秒），默认 `20`
- `control_hz` (必需): 控制频率（Hz），默认 `200`
- `aux_query_hz` (必需): 辅助查询频率（Hz），默认 `50`

## 完整示例

参考 `config/lyenbot_sdk.yaml.example` 或 `参考文件/lyenbot参考/lyenbot_sdk/config/Motor_config.yaml`

## 向后兼容性

代码支持以下向后兼容：

1. **can_buses**：
   - 支持旧格式 `can.interfaces`
   - 支持扩展字段 `enabled`, `auto_setup` 等

2. **motors**：
   - 支持旧格式 `slot`（映射到 `slot_index`）
   - 支持旧格式 `joint`（映射到 `joint_name`）
   - 支持旧格式 `expected`（映射到 `verify`）
   - 支持直接在 motor 下写 `q_min`/`q_max`（映射到 `limits`）

3. **dds**：
   - 支持旧格式 `topic_cmd`（映射到 `cmd_topic`）
   - 支持旧格式 `topic_state`（映射到 `state_topic`）

4. **safety**：
   - 支持旧格式 `timing`（映射到 `safety`）
   - 支持旧字段名 `aux_hz`（映射到 `aux_query_hz`）
   - 支持旧字段名 `state_stale_main_ms`（映射到 `state_timeout_ms`）

## 验证配置

使用 Python 验证配置文件格式：

```bash
python3 -c "
import yaml
with open('config/lyenbot_sdk.yaml', 'r') as f:
    cfg = yaml.safe_load(f)
    print('配置格式正确')
"
```

或运行服务器测试：

```bash
./build/lyenbot_sdk_server --config config/lyenbot_sdk.yaml
```
