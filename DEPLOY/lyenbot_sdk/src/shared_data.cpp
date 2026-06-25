#include "lyenbot_sdk/shared_data.hpp"

#include <algorithm>
#include <cmath>

namespace lyenbot_sdk {

SharedData::SharedData() {
  ClearCache();
}

void SharedData::ClearCache() {
  // 清空运行期缓存与派生映射，避免重载配置时残留旧数据。
  for (auto &present : slot_present_) {
    present = false;
  }
  for (auto &cache : cmd_cache_) {
    cache = CmdCache{};
  }
  for (auto &state : state_cache_) {
    state = StateCache{};
  }
  for (auto &cache : parallel_cmd_cache_) {
    cache = ParallelCmdCache{};
  }
  for (auto &state : parallel_state_cache_) {
    state = ParallelStateCache{};
  }
  for (auto &slots : bus_slots_) {
    slots.clear();
  }
  for (auto &map : bus_can_to_slot_) {
    map.clear();
  }
  ankle_left_ = AnkleSlots{};
  ankle_right_ = AnkleSlots{};
  for (auto &item : motor_output_map_) {
    item.scale = 1.0f;
    item.offset = 0.0f;
  }
  // 清空 IMU 缓存。
  {
    std::unique_lock<std::mutex> lock(imu_mu_);
    imu_cache_ = ImuStateCache{};
  }
}

void SharedData::SetMappings(const std::vector<SlotMapping> &mappings) {
  ClearCache();
  // 建立 slot->(bus,can_id) 与 (bus,can_id)->slot 的双向索引，
  // 运行期调度/接收只做 O(1) 查询，避免反复遍历配置。
  for (const auto &mapping : mappings) {
    if (mapping.slot < 0 || mapping.slot >= kSlotCount) {
      continue;
    }
    slot_map_[mapping.slot] = mapping;
    slot_present_[mapping.slot] = true;
    if (mapping.bus_index >= 0 && mapping.bus_index < kBusCount) {
      bus_slots_[mapping.bus_index].push_back(mapping.slot);
      bus_can_to_slot_[mapping.bus_index][mapping.can_id] = mapping.slot;
    }

    if (mapping.can_id == 0x25) {
      ankle_left_.left = true;
      ankle_left_.proximal_slot = mapping.slot;
      ankle_left_.pitch_slot = mapping.slot;
    } else if (mapping.can_id == 0x26) {
      ankle_left_.left = true;
      ankle_left_.distal_slot = mapping.slot;
      ankle_left_.roll_slot = mapping.slot;
    } else if (mapping.can_id == 0x05) {
      ankle_right_.left = false;
      ankle_right_.proximal_slot = mapping.slot;
      ankle_right_.pitch_slot = mapping.slot;
    } else if (mapping.can_id == 0x06) {
      ankle_right_.left = false;
      ankle_right_.distal_slot = mapping.slot;
      ankle_right_.roll_slot = mapping.slot;
    }
  }

  for (int bus = 0; bus < kBusCount; ++bus) {
    auto &slots = bus_slots_[bus];
    std::sort(slots.begin(), slots.end());
  }

  // 标记有效 slot，供 LowState 诊断字段对外透出“是否在位”。
  for (int slot = 0; slot < kSlotCount; ++slot) {
    if (slot_present_[slot]) {
      state_cache_[slot].flags |= kFlagPresent;
    }
  }

  ankle_left_.valid = (ankle_left_.proximal_slot >= 0 && ankle_left_.distal_slot >= 0);
  ankle_right_.valid = (ankle_right_.proximal_slot >= 0 && ankle_right_.distal_slot >= 0);
}

void SharedData::UpdateCmd(int slot, const dds_types::MotorCmd &cmd, uint64_t ts_ns) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 单 slot 互斥：DDS 接收线程写入命令，CAN Tick 线程读取快照。
  // 锁粒度按 slot 拆分，避免 35 路互相阻塞。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &cache = cmd_cache_[slot];
  cache.has_cmd = true;
  cache.mode = cmd.mode();
  cache.q = cmd.q();
  cache.dq = cmd.dq();
  cache.tau = cmd.tau();
  cache.kp = cmd.kp();
  cache.kd = cmd.kd();
  cache.last_ts_ns = ts_ns;
  cache.seq++;
}

void SharedData::UpdateParallelCmd(int slot, const dds_types::MotorCmd &cmd, uint64_t ts_ns) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &cache = parallel_cmd_cache_[slot];
  cache.has_cmd = true;
  cache.mode = cmd.mode();
  cache.q = cmd.q();
  cache.dq = cmd.dq();
  cache.tau = cmd.tau();
  cache.kp = cmd.kp();
  cache.kd = cmd.kd();
  cache.last_ts_ns = ts_ns;
  cache.seq++;
}

bool SharedData::GetCmdSnapshot(int slot, MotorCmdSnapshot *out) const {
  if (!out || slot < 0 || slot >= kSlotCount) {
    return false;
  }
  // 读线程使用快照拷贝，缩短持锁时间，保证 200Hz Tick 的实时性。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  const auto &cache = cmd_cache_[slot];
  if (!cache.has_cmd) {
    return false;
  }
  out->has_cmd = cache.has_cmd;
  out->mode = cache.mode;
  out->q = cache.q;
  out->dq = cache.dq;
  out->tau = cache.tau;
  out->kp = cache.kp;
  out->kd = cache.kd;
  out->ts_ns = cache.last_ts_ns;
  out->seq = cache.seq;
  out->last_enable_sent = cache.last_enable_sent;
  return true;
}

void SharedData::SetEnableSent(int slot, bool enabled) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 记录“已下发到电机的使能状态”，用于检测使能切换，
  // 切换时本 tick 只发 0x30，不发 0x35。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  cmd_cache_[slot].last_enable_sent = enabled;
}

void SharedData::UpdateFrom0x10(int slot, float q, float dq, float tau) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 主反馈 0x10：更新位置/速度/力矩，并刷新“主反馈时间戳”。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.q = q;
  state.dq = dq;
  state.tau = tau;
  state.last_main_ts_ns = NowNs();
}

void SharedData::UpdateParallelState(int slot, float q, float dq, float tau) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = parallel_state_cache_[slot];
  state.q = q;
  state.dq = dq;
  state.tau = tau;
  state.last_main_ts_ns = NowNs();
}

void SharedData::UpdateFrom0x12(int slot, float vol, float current) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 辅助反馈 0x12：更新母线电压/电流，同时刷新“辅反馈时间戳”。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.vol = vol;
  state.current = current;
  state.last_aux_ts_ns = NowNs();
}

void SharedData::UpdateFrom0x15(int slot, float t_motor, float t_mos) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 温度以 int16 保存并按 0.01 缩放，保持与 DDS LowState 字段一致。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.temp_motor_raw = static_cast<int16_t>(std::lround(t_motor * 100.0f));
  state.temp_mos_raw = static_cast<int16_t>(std::lround(t_mos * 100.0f));
  state.last_aux_ts_ns = NowNs();
}

void SharedData::UpdateFrom0x17(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.encoder_high = value;
  state.last_aux_ts_ns = NowNs();
}

void SharedData::UpdateFrom0x18(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.encoder_low = value;
  state.last_aux_ts_ns = NowNs();
}

void SharedData::UpdateFault(int slot, uint32_t fault_bits) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 故障位来自 0x11 广播：保留最新值，同时更新故障标志位。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  auto &state = state_cache_[slot];
  state.fault_bits = fault_bits;
  if (fault_bits != 0) {
    state.flags |= kFlagFault;
  } else {
    state.flags &= ~kFlagFault;
  }
}

void SharedData::SetFlag(int slot, MotorDiagFlags flag, bool value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 诊断标志按 slot 聚合，通过 LowState.reserve[0] 对外发布。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  if (value) {
    state_cache_[slot].flags |= static_cast<uint32_t>(flag);
  } else {
    state_cache_[slot].flags &= ~static_cast<uint32_t>(flag);
  }
}

bool SharedData::GetStateTimes(int slot, uint64_t *main_ns, uint64_t *aux_ns) const {
  if (slot < 0 || slot >= kSlotCount) {
    return false;
  }
  // 返回最新主/辅反馈时间戳，供调度线程计算超时/掉线诊断。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  if (main_ns) {
    *main_ns = state_cache_[slot].last_main_ts_ns;
  }
  if (aux_ns) {
    *aux_ns = state_cache_[slot].last_aux_ts_ns;
  }
  return true;
}

bool SharedData::GetCurrentPosition(int slot, float *q) const {
  if (slot < 0 || slot >= kSlotCount || !q) {
    return false;
  }
  // 返回当前位置，用于初始化检查。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  *q = state_cache_[slot].q;
  return true;
}

bool SharedData::GetMotorState(int slot, float *q, float *dq, float *tau) const {
  if (slot < 0 || slot >= kSlotCount) {
    return false;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  if (q) {
    *q = state_cache_[slot].q;
  }
  if (dq) {
    *dq = state_cache_[slot].dq;
  }
  if (tau) {
    *tau = state_cache_[slot].tau;
  }
  return true;
}

void SharedData::UpdateFrom0x19(int slot, float q) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  // 更新 0x19 地址的绝对位置。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].q_0x19 = q;
  state_cache_[slot].last_0x19_ts_ns = NowNs();
}

bool SharedData::Get0x19Position(int slot, float *q) const {
  if (slot < 0 || slot >= kSlotCount || !q) {
    return false;
  }
  // 返回 0x19 位置，用于初始化检查。
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  if (state_cache_[slot].last_0x19_ts_ns == 0) {
    return false;
  }
  *q = state_cache_[slot].q_0x19;
  return true;
}

void SharedData::UpdateVerifyDeviceModel(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_device_model = value;
  state_cache_[slot].verify_valid_mask |= kVerifyDeviceModel;
}

void SharedData::UpdateVerifySerial(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_serial = value;
  state_cache_[slot].verify_valid_mask |= kVerifySerial;
}

void SharedData::UpdateVerifyUid(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_uid = value;
  state_cache_[slot].verify_valid_mask |= kVerifyUid;
}

void SharedData::UpdateVerifyHwVersion(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_hw_version = value;
  state_cache_[slot].verify_valid_mask |= kVerifyHwVersion;
}

void SharedData::UpdateVerifySwVersion(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_sw_version = value;
  state_cache_[slot].verify_valid_mask |= kVerifySwVersion;
}

void SharedData::UpdateVerifyMotorModel(int slot, uint16_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_motor_model = value;
  state_cache_[slot].verify_valid_mask |= kVerifyMotorModel;
}

void SharedData::UpdateVerifyBootloaderVersion(int slot, uint32_t value) {
  if (slot < 0 || slot >= kSlotCount) {
    return;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  state_cache_[slot].verify_bootloader_version = value;
  state_cache_[slot].verify_valid_mask |= kVerifyBootloaderVersion;
}

bool SharedData::GetVerifyCache(int slot,
                                uint32_t *device_model,
                                uint32_t *serial,
                                uint32_t *uid,
                                uint32_t *hw_version,
                                uint32_t *sw_version,
                                uint32_t *motor_model,
                                uint32_t *bootloader_version,
                                uint32_t *valid_mask) const {
  if (slot < 0 || slot >= kSlotCount) {
    return false;
  }
  std::lock_guard<std::mutex> lock(slot_mu_[slot]);
  if (device_model) {
    *device_model = state_cache_[slot].verify_device_model;
  }
  if (serial) {
    *serial = state_cache_[slot].verify_serial;
  }
  if (uid) {
    *uid = state_cache_[slot].verify_uid;
  }
  if (hw_version) {
    *hw_version = state_cache_[slot].verify_hw_version;
  }
  if (sw_version) {
    *sw_version = state_cache_[slot].verify_sw_version;
  }
  if (motor_model) {
    *motor_model = state_cache_[slot].verify_motor_model;
  }
  if (bootloader_version) {
    *bootloader_version = state_cache_[slot].verify_bootloader_version;
  }
  if (valid_mask) {
    *valid_mask = state_cache_[slot].verify_valid_mask;
  }
  return true;
}

void SharedData::SnapshotLowState(dds_types::LowState *out) const {
  if (!out) {
    return;
  }
  // 组装完整 LowState：先清零所有字段，再逐个填充 motor_state。
  // 这样客户端即使只关心电机数组，也能得到一致的消息结构。
  *out = dds_types::LowState();
  const uint8_t mode_pr = mode_pr_.load();
  out->mode_pr(mode_pr);
  out->mode_machine(0);
  out->tick(0);
  out->crc(0);

  auto &version = out->version();
  version[0] = 0;
  version[1] = 0;

  auto &imu = out->imu_state();
  SnapshotImuState(&imu);

  auto &wireless = out->wireless_remote();
  for (size_t i = 0; i < wireless.size(); ++i) {
    wireless[i] = 0;
  }

  auto &reserve_msg = out->reserve();
  for (size_t i = 0; i < reserve_msg.size(); ++i) {
    reserve_msg[i] = 0;
  }

  auto &states = out->motor_state();
  for (int slot = 0; slot < kSlotCount; ++slot) {
    // 逐 slot 加锁，避免 DDS 发送与 CAN 接收互相阻塞。
    std::lock_guard<std::mutex> lock(slot_mu_[slot]);
    auto &dst = states[slot];

    // mode 直接镜像最近的命令；其余字段来自 CAN 反馈缓存。
    dst.mode(cmd_cache_[slot].mode);
    // bool use_parallel = (mode_pr == 0) && IsAnkleSlot(slot);
    if (false) {
      const auto &map = motor_output_map_[slot];
      //  dst.q((parallel_state_cache_[slot].q - map.offset) / map.scale);
      dst.q(parallel_state_cache_[slot].q);

      dst.dq(parallel_state_cache_[slot].dq);
      dst.tau_est(parallel_state_cache_[slot].tau);
    } else {
      const auto &map = motor_output_map_[slot];
      // dst.q((state_cache_[slot].q - map.offset) / map.scale);
     dst.q(state_cache_[slot].q);
      dst.dq(state_cache_[slot].dq);
      dst.tau_est(state_cache_[slot].tau);
    }
    dst.ddq(0.0f);
    #ifndef UNITREE_SUPPORT
    dst.q_raw(0.0f);
    dst.dq_raw(0.0f);
    dst.ddq_raw(0.0f);
    #endif

    auto &temp = dst.temperature();
    temp[0] = state_cache_[slot].temp_motor_raw;
    temp[1] = state_cache_[slot].temp_mos_raw;

    auto &sensor = dst.sensor();
    sensor[0] = state_cache_[slot].encoder_high;
    sensor[1] = state_cache_[slot].encoder_low;

    dst.vol(state_cache_[slot].vol);
    dst.motorstate(state_cache_[slot].fault_bits);

    // reserve[0] 放诊断标志，其余 reserve 清零。
    auto &reserve = dst.reserve();
    reserve[0] = state_cache_[slot].flags;
    for (size_t i = 1; i < reserve.size(); ++i) {
      reserve[i] = 0;
    }
  }
}

void SharedData::UpdateModePr(uint8_t mode_pr) {
  mode_pr_.store(mode_pr);
}

uint8_t SharedData::ModePr() const {
  return mode_pr_.load();
}

const std::vector<int> &SharedData::BusSlots(int bus_index) const {
  if (bus_index < 0 || bus_index >= kBusCount) {
    static const std::vector<int> kEmpty;
    return kEmpty;
  }
  return bus_slots_[bus_index];
}

bool SharedData::FindSlot(int bus_index, uint16_t can_id, int *slot) const {
  if (bus_index < 0 || bus_index >= kBusCount) {
    return false;
  }
  auto it = bus_can_to_slot_[bus_index].find(can_id);
  if (it == bus_can_to_slot_[bus_index].end()) {
    return false;
  }
  if (slot) {
    *slot = it->second;
  }
  return true;
}

const SlotMapping *SharedData::GetSlotMapping(int slot) const {
  if (slot < 0 || slot >= kSlotCount || !slot_present_[slot]) {
    return nullptr;
  }
  return &slot_map_[slot];
}

void SharedData::SetMotorOutputMap(const std::array<MotorOutputMap, kSlotCount> &map,
                                   const std::array<bool, kSlotCount> &defined) {
  for (int slot = 0; slot < kSlotCount; ++slot) {
    if (defined[slot]) {
      motor_output_map_[slot] = map[slot];
    }
  }
}

MotorOutputMap SharedData::GetMotorOutputMap(int slot) const {
  if (slot < 0 || slot >= kSlotCount) {
    return MotorOutputMap{};
  }
  return motor_output_map_[slot];
}

bool SharedData::GetAnkleSlots(bool left, AnkleSlots *out) const {
  if (!out) {
    return false;
  }
  *out = left ? ankle_left_ : ankle_right_;
  return out->valid;
}

bool SharedData::IsAnkleSlot(int slot) const {
  return slot == ankle_left_.proximal_slot ||
         slot == ankle_left_.distal_slot ||
         slot == ankle_right_.proximal_slot ||
         slot == ankle_right_.distal_slot;
}

void SharedData::UpdateImuState(const float quat[4], const float gyr[3],
                                 const float acc[3], float roll, float pitch, float yaw,
                                 int16_t temp) {
  // IMU 数据更新：串口读取线程写入，使用 unique_lock 确保线程安全。
  std::unique_lock<std::mutex> lock(imu_mu_);
  memcpy(imu_cache_.quaternion, quat, sizeof(float) * 4);
  memcpy(imu_cache_.gyroscope, gyr, sizeof(float) * 3);
  memcpy(imu_cache_.accelerometer, acc, sizeof(float) * 3);
  imu_cache_.rpy[0] = roll;
  imu_cache_.rpy[1] = pitch;
  imu_cache_.rpy[2] = yaw;
  imu_cache_.temperature = temp;
  imu_cache_.last_update_ns = NowNs();
  imu_cache_.valid = true;
}

void SharedData::SnapshotImuState(dds_types::IMUState *out) const {
  if (!out) {
    return;
  }
  // IMU 数据快照：DDS 发布线程读取，使用 unique_lock 确保线程安全。
  std::unique_lock<std::mutex> lock(imu_mu_);
  if (imu_cache_.valid) {
    auto &quat = out->quaternion();
    auto &gyr = out->gyroscope();
    auto &acc = out->accelerometer();
    auto &rpy = out->rpy();
    for (int i = 0; i < 4; ++i) {
      quat[i] = imu_cache_.quaternion[i];
    }
    for (int i = 0; i < 3; ++i) {
      gyr[i] = imu_cache_.gyroscope[i];
      acc[i] = imu_cache_.accelerometer[i];
      rpy[i] = imu_cache_.rpy[i];
    }
    out->temperature(imu_cache_.temperature);
  } else {
    // 无效数据，填充零值。
    *out = dds_types::IMUState();
  }
}

}  // namespace lyenbot_sdk
