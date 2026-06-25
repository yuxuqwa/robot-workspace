#include "lyenbot_sdk/motor/motor_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>
#include <sstream>
#include <thread>

#include <unistd.h>

#include "lyenbot_sdk/types.hpp"
#include "lyenbot_sdk/motor/ankle_kinematics.hpp"

namespace lyenbot_sdk {

namespace {

float Clamp(float value, float min_value, float max_value) {
  return std::max(min_value, std::min(value, max_value));
}

}  // namespace

bool MotorRuntime::Init(const SdkConfig &cfg, std::string *err) {
  cfg_ = cfg;

  // 初始化时构建 slot 映射，运行期只查表，不再解析配置。
  std::vector<SlotMapping> mappings;
  mappings.reserve(cfg_.motors.size());
  for (const auto &motor : cfg_.motors) {
    SlotMapping mapping;
    mapping.slot = motor.slot_index;
    mapping.bus_index = motor.bus_index;
    mapping.can_id = motor.can_id;
    mapping.joint_name = motor.joint_name;

    #ifdef UNITREE_SUPPORT
    mapping.joint_id = motor.joint_id;
    #endif

    mapping.q_min = motor.limits.q_min;
    mapping.q_max = motor.limits.q_max;
    mappings.push_back(mapping);
  }
  shared_.SetMappings(mappings);
  std::array<MotorOutputMap, kSlotCount> output_map{};
  for (int slot = 0; slot < kSlotCount; ++slot) {
    output_map[slot].scale = cfg_.motor_output_map[slot].scale;
    output_map[slot].offset = cfg_.motor_output_map[slot].offset;
  }
  shared_.SetMotorOutputMap(output_map, cfg_.motor_output_defined);

  for (int bus = 0; bus < kBusCount; ++bus) {
    if (!cfg_.can_defined[bus]) {
      continue;
    }
    const auto &iface = cfg_.can_buses[bus];
    if (!iface.enabled) {
      continue;
    }
    std::string err_buf;
    // 拉起 SocketCAN 口（需要 root 或 CAP_NET_ADMIN 权限）。
    if (!can_io::SetupInterface(iface, &err_buf)) {
      if (err) {
        *err = err_buf;
      }
      return false;
    }
    int fd = can_io::OpenSocket(iface.name, &err_buf);
    if (fd < 0) {
      if (err) {
        *err = err_buf;
      }
      return false;
    }
    // 可选：增大缓冲区，降低高频控制下的丢包概率。
    if (!can_io::SetSocketOptions(fd, iface.sndbuf_bytes, iface.rcvbuf_bytes, &err_buf)) {
      if (err) {
        *err = err_buf;
      }
      ::close(fd);
      return false;
    }
    can_fd_[bus] = fd;
  }

  // DDS 桥负责命令接收 + 状态发布线程。
  if (!dds_.Init(cfg_.dds, cfg_.timing(), &shared_, err)) {
    return false;
  }

  // 总线初始化完成，进行电机初始位置检查和 verify 参数检查
  if (!PerformMotorChecks(err)) {
    return false;
  }

  if (err) {
    err->clear();
  }
  return true;
}

bool MotorRuntime::PerformMotorChecks(std::string *err) {
  // 启动接收线程以接收电机反馈
  stop_.store(false);
  for (int bus = 0; bus < kBusCount; ++bus) {
    if (can_fd_[bus] >= 0) {
      bus_rx_th_[bus] = std::thread(&MotorRuntime::BusRxLoop, this, bus);
    }
  }

  // 等待一段时间让电机反馈稳定
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  bool all_checks_passed = true;
  std::ostringstream error_msgs;

  // 对每个电机进行检查
  for (const auto &motor : cfg_.motors) {
    int bus_index = motor.bus_index;
    if (bus_index < 0 || bus_index >= kBusCount || can_fd_[bus_index] < 0) {
      continue;
    }

    // 检查初始位置
    if (motor.check_initial_position_on_startup) {
      // 发送读取命令触发反馈
      std::vector<can_frame> frames;
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x10));
      std::string send_err;
      can_io::SendBatch(can_fd_[bus_index], frames, &send_err);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));

      float current_q = 0.0f;
      uint64_t main_ts = 0;
      shared_.GetStateTimes(motor.slot_index, &main_ts, nullptr);
      if (!shared_.GetCurrentPosition(motor.slot_index, &current_q) || main_ts == 0) {
        all_checks_passed = false;
        error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                   << "): Failed to read current position (0x10)\n";
        continue;
      }

      // 检查位置误差
      float position_error = std::abs(current_q - motor.start_position);
      if (position_error > motor.start_angle_error_tolerance) {
        all_checks_passed = false;
        error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                   << "): Initial position error " << position_error * 180.0f / 3.14159265358979323846f
                   << " degrees exceeds tolerance " << motor.start_angle_error_tolerance * 180.0f / 3.14159265358979323846f
                   << " degrees (current=" << current_q << ", expected=" << motor.start_position << ")\n";
      } else {
        std::cout << "[lyenbot_sdk] Motor slot " << motor.slot_index << " (" << motor.joint_name
                  << "): Initial position check passed (current=" << current_q
                  << ", expected=" << motor.start_position << ", error=" << position_error * 180.0f / 3.14159265358979323846f
                  << " degrees)\n";
      }

      // 检查绝对位置（0x10 与 0x19 的误差）
      float q_0x10 = current_q;
      float q_0x19 = 0.0f;

      // 读取 0x19 地址
      frames.clear();
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x19));
      can_io::SendBatch(can_fd_[bus_index], frames, &send_err);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));

      // 从共享数据读取 0x19 位置
      if (!shared_.Get0x19Position(motor.slot_index, &q_0x19)) {
        all_checks_passed = false;
        error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                   << "): Failed to read output position (0x19)\n";
      } else {
        float absolute_error = std::abs(q_0x10 - q_0x19);
        if (absolute_error > motor.absolute_position_error_tolerance) {
          all_checks_passed = false;
          error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                     << "): Absolute position error " << absolute_error * 180.0f / 3.14159265358979323846f
                     << " degrees exceeds tolerance " << motor.absolute_position_error_tolerance * 180.0f / 3.14159265358979323846f
                     << " degrees (0x10=" << q_0x10 << ", 0x19=" << q_0x19 << ")\n";
        }
      }
    }

    // 检查 verify 参数
    if (motor.check_verify_params_on_startup) {
      std::vector<can_frame> frames;
      frames.reserve(7);
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x01));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x02));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x03));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x04));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x05));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x06));
      frames.push_back(can_protocol::EncodeRead(motor.can_id, 0x07));
      std::string send_err;
      can_io::SendBatch(can_fd_[bus_index], frames, &send_err);
      std::this_thread::sleep_for(std::chrono::milliseconds(200));

      uint32_t device_model = 0;
      uint32_t serial = 0;
      uint32_t uid = 0;
      uint32_t hw_version = 0;
      uint32_t sw_version = 0;
      uint32_t motor_model = 0;
      uint32_t bootloader_version = 0;
      uint32_t valid_mask = 0;
      if (!shared_.GetVerifyCache(motor.slot_index,
                                  &device_model,
                                  &serial,
                                  &uid,
                                  &hw_version,
                                  &sw_version,
                                  &motor_model,
                                  &bootloader_version,
                                  &valid_mask)) {
        all_checks_passed = false;
        error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                   << "): Failed to read verify parameters\n";
        continue;
      }

      auto check_field = [&](const char *name, uint32_t expected, uint32_t actual, uint32_t mask_bit) {
        if (expected == 0) {
          return;
        }
        if ((valid_mask & mask_bit) == 0) {
          all_checks_passed = false;
          error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                     << "): Verify " << name << " not received\n";
          return;
        }
        if (expected != actual) {
          all_checks_passed = false;
          error_msgs << "Motor slot " << motor.slot_index << " (" << motor.joint_name
                     << "): Verify " << name << " mismatch (expected=" << expected
                     << ", actual=" << actual << ")\n";
        }
      };

      check_field("device_model", motor.verify.device_model, device_model, kVerifyDeviceModel);
      check_field("serial", motor.verify.serial, serial, kVerifySerial);
      check_field("uid", motor.verify.uid, uid, kVerifyUid);
      check_field("hw_version", motor.verify.hw_version, hw_version, kVerifyHwVersion);
      check_field("sw_version", motor.verify.sw_version, sw_version, kVerifySwVersion);
      check_field("motor_model", motor.verify.motor_model, motor_model, kVerifyMotorModel);
      check_field("bootloader_version", motor.verify.bootloader_version, bootloader_version, kVerifyBootloaderVersion);
    }
  }

  // 停止接收线程
  stop_.store(true);
  for (int bus = 0; bus < kBusCount; ++bus) {
    if (bus_rx_th_[bus].joinable()) {
      bus_rx_th_[bus].join();
    }
  }

  if (!all_checks_passed) {
    if (err) {
      *err = "Motor initialization checks failed:\n" + error_msgs.str();
    }
    std::cerr << "[lyenbot_sdk] ERROR: " << error_msgs.str();
    return false;
  }

  std::cout << "[lyenbot_sdk] All motor initialization checks passed\n";
  return true;
}

void MotorRuntime::Start() {
  stop_.store(false);
  // 先启动 DDS，确保命令缓存可用，再启动 CAN 200Hz tick。
  dds_.Start();
  for (int bus = 0; bus < kBusCount; ++bus) {
    bus_rx_th_[bus] = std::thread(&MotorRuntime::BusRxLoop, this, bus);
    bus_tick_th_[bus] = std::thread(&MotorRuntime::BusTickLoop, this, bus);
  }
}

void MotorRuntime::Stop() {
  stop_.store(true);
  // 先停 DDS，避免关 CAN 后仍发布旧状态。
  dds_.Stop();
  for (int bus = 0; bus < kBusCount; ++bus) {
    if (bus_rx_th_[bus].joinable()) {
      bus_rx_th_[bus].join();
    }
    if (bus_tick_th_[bus].joinable()) {
      bus_tick_th_[bus].join();
    }
  }
  for (int bus = 0; bus < kBusCount; ++bus) {
    if (can_fd_[bus] >= 0) {
      ::close(can_fd_[bus]);
      can_fd_[bus] = -1;
    }
  }
}

void MotorRuntime::BusRxLoop(int bus_index) {
  // 每条 CAN 总线一个接收线程：阻塞读 -> 解码 -> 更新共享缓存。
  while (!stop_.load()) {
    if (bus_index < 0 || bus_index >= kBusCount || can_fd_[bus_index] < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    can_frame frame{};
    std::string err;
      if (!can_io::ReadFrame(can_fd_[bus_index], &frame, &err)) {
        if (!err.empty()) {
          std::cerr << "[lyenbot_sdk] ERROR: can rx error bus=" << bus_index
                    << " err=" << err << std::endl;
        }
        continue;
      }
    can_protocol::Decoded d;
    if (!can_protocol::Decode(frame, &d)) {
      continue;
    }
    int slot = -1;
    if (!shared_.FindSlot(bus_index, d.can_id, &slot)) {
      // 未找到slot的CAN帧（静默忽略，不输出日志）
      continue;
    }
    // 按地址分发（0x10/0x12/0x15/0x11）。
    HandleDecodedFrame(bus_index, d, slot);
  }
}

void MotorRuntime::BusTickLoop(int bus_index) {
  // 每条总线一个调度循环（单线程）：
  // 1) 以 control_hz 为周期运行，每个 tick 有固定截止时间。
  // 2) 本 tick 内先构建主控帧，再按需分配辅助帧。
  // 3) 发送采用“每轮每电机最多一帧”的轮询策略。
  // 4) 轮间等待 round_delay_us，但不会跨过 tick 截止时间。
  // 5) 若 tick 内耗时超出截止时间，丢弃剩余帧并告警。
  const int control_hz = std::max(1, cfg_.timing().control_hz);
  const int sync_ticks = std::max(1, cfg_.timing().aux_data_sync_ticks);
  const auto tick_period = std::chrono::microseconds(1000000 / control_hz);
  const uint64_t tick_period_ns = static_cast<uint64_t>(tick_period.count()) * 1000ULL;
  const int round_delay_us = std::max(0, cfg_.timing().round_delay_us);
  const auto round_delay = std::chrono::microseconds(round_delay_us);
  const uint64_t cmd_timeout_ns = static_cast<uint64_t>(cfg_.timing().cmd_timeout_ms) * 1000000ULL;
  const uint64_t stale_main_ns = static_cast<uint64_t>(cfg_.timing().state_timeout_ms) * 1000000ULL;
  const uint64_t stale_aux_ns = static_cast<uint64_t>(cfg_.timing().state_timeout_ms) * 1000000ULL;

  // hold_*：用于使能切换时保持上一时刻位置，避免同 tick 内混叠 0x35。
  static thread_local std::array<bool, kSlotCount> hold_active{};
  static thread_local std::array<uint64_t, kSlotCount> hold_seq{};
  static thread_local std::array<float, kSlotCount> hold_q{};
  // last_aux_ts：记录每个电机上次发送辅助帧的时间戳，用于最小间隔限制。
  static thread_local std::array<uint64_t, kSlotCount> last_aux_ts{};
  // 记录当前 tick 内哪些 slot 处于“使能状态切换”过程，用于约束辅助帧 0x30/0x31 的发送。
  static thread_local std::array<bool, kSlotCount> transition_tick{};
  // 仅失能时用主帧改 Kp/Kd：phase 0=发 0x30，1=本帧发 Kp(0x48)，2=本帧发 Kd(0x49)。初值均为 1。
  static thread_local std::array<int, kSlotCount> kp_kd_phase;
  static thread_local bool kp_kd_phase_inited = false;

  static thread_local std::array<float, kSlotCount> last_sent_kp{};
  static thread_local std::array<float, kSlotCount> last_sent_kd{};
  if (!kp_kd_phase_inited) {
    kp_kd_phase.fill(1);
    last_sent_kp.fill(0.0f);
    last_sent_kd.fill(0.0f);
    kp_kd_phase_inited = true;
  }
  // 失能时仅当“已下发过至少一次”且 kp/kd 变化时才再发 0x48/0x49，避免启动时一直发。
  static thread_local std::array<bool, kSlotCount> kp_kd_ever_sent{};
  static thread_local auto last_tick_log_time = std::chrono::steady_clock::now();
  while (!stop_.load()) {
    // tick 起点与截止时间：所有“不得超时”的判断以此为准。
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + tick_period;
    const auto t0_us = std::chrono::duration_cast<std::chrono::microseconds>(
        t0.time_since_epoch()).count();
    std::vector<long long> round_start_offsets_us;
    std::vector<long long> round_end_offsets_us;
    std::vector<long long> round_wait_actual_us;
    if (bus_index < 0 || bus_index >= kBusCount || can_fd_[bus_index] < 0) {
      SleepUntil(t0 + tick_period);
      continue;
    }

    // 以单调时钟获取当前时间（用于超时判断与辅助间隔控制）。
    const uint64_t now = NowNs();
    // 该总线当前关联的 slot 列表（配置映射后固定）。
    const auto &slots = shared_.BusSlots(bus_index);
    round_start_offsets_us.reserve(slots.size() + 4);
    round_end_offsets_us.reserve(slots.size() + 4);
    round_wait_actual_us.reserve(slots.size() + 4);
    struct PendingSlotFrames {
      bool has_main = false;
      bool allow_aux = false;
      can_frame main{};
      std::vector<can_frame> aux_list{};
    };
    // 是否启用辅助帧（可由配置开关控制）。
    const bool aux_enabled = cfg_.timing().enable_aux;
    std::array<PendingSlotFrames, kSlotCount> pending{};
    std::array<bool, kSlotCount> aux_assigned{};
    aux_assigned.fill(false);
    // 1) 构建主控帧：命令超时/失能/使能切换/正常控制四类路径。
    for (int slot : slots) {
      const SlotMapping *mapping = shared_.GetSlotMapping(slot);
      if (!mapping) {
        continue;
      }
      pending[slot].allow_aux = aux_enabled;
      MotorCmdSnapshot cmd;
      bool has_cmd = shared_.GetCmdSnapshot(slot, &cmd);
      bool timeout = true;
      if (has_cmd) {
        timeout = (now > cmd.ts_ns) && ((now - cmd.ts_ns) > cmd_timeout_ns);
      }

      transition_tick[slot] = false;

      // 命令超时：强制下发 disable(0x30=0) 作为安全策略。
      shared_.SetFlag(slot, kFlagCmdTimeout, timeout);
      if (timeout) {
        pending[slot].has_main = true;
        pending[slot].main = can_protocol::EncodeFastWriteU8(mapping->can_id, 0x30, 0);
        shared_.SetEnableSent(slot, false);
        hold_active[slot] = false;
        continue;
      }

      // 如果没有命令，跳过（不应该发生，但作为保护）
      if (!has_cmd) {
        continue;
      }
      // 修改kp,kd阶段，如果前后两次kp,kd不相同，则发送kp,kd
      if (kp_kd_phase[slot] == 1&&(cmd.kp != last_sent_kp[slot] || cmd.kd != last_sent_kd[slot]))
        { pending[slot].has_main = true;
          pending[slot].main = can_protocol::EncodeWriteF32(mapping->can_id, 0x48, cmd.kp);
          last_sent_kp[slot] = cmd.kp;
          std::cout << "[INFO] kp has been change to  " <<cmd.kp<<std::endl;
          kp_kd_phase[slot] = 2;

          continue;
        }
      else if (kp_kd_phase[slot] == 2)
        { pending[slot].has_main = true;
          pending[slot].main = can_protocol::EncodeWriteF32(mapping->can_id, 0x49, cmd.kd);
          last_sent_kd[slot] = cmd.kd;
          std::cout << "[INFO] kd has been change to  " <<cmd.kd<<std::endl;
          kp_kd_phase[slot] = 1;
          continue;
        }

      bool desired_enable = (cmd.mode == 1);
      if (!desired_enable) {
        // 失能时允许用主控帧修改 Kp/Kd：两帧主控依次写 0x48(Kp)、0x49(Kd)，0x05 快写 float32。
        shared_.SetEnableSent(slot, false);
        hold_active[slot] = false;
        pending[slot].has_main = true;
        pending[slot].main = can_protocol::EncodeFastWriteU8(mapping->can_id, 0x30, 0);
        continue;
        }

      // 能执行到这里说明 desired_enable 已为 true；enable_changed 表示 失能→使能，本 tick 只发 0x30=1。
      // 使能后不允许修改 Kp/Kd，只发 0x35。
      bool enable_changed = (desired_enable != cmd.last_enable_sent);
      if (enable_changed) {
        transition_tick[slot] = true;
        pending[slot].has_main = true;
        pending[slot].main = can_protocol::EncodeFastWriteU8(mapping->can_id, 0x30, 1);
        pending[slot].allow_aux = true;
        float current_q = 0.0f;
        if (!shared_.GetCurrentPosition(slot, &current_q)) {
          current_q = cmd.q;
        }

        hold_active[slot] = true;
        hold_seq[slot] = cmd.seq;
        hold_q[slot] = current_q;
        shared_.SetEnableSent(slot, true);
        continue;
      }

      // 正常控制：位置目标 0x35，带关节限幅。
      float q = cmd.q;
      if (hold_active[slot]) {
        if (cmd.seq != hold_seq[slot]) {
          hold_active[slot] = false;
        } else {
          q = hold_q[slot];
        }
      }
      float original_q = q;
      q = Clamp(q, mapping->q_min, mapping->q_max);

      // 如果超出限位范围，输出警告（每个 slot 每秒最多一次）
      if (q != original_q) {
        static thread_local std::array<uint64_t, kSlotCount> last_warn_ts{};
        constexpr uint64_t kWarnIntervalNs = 1000000000ULL;
        if ((now - last_warn_ts[slot]) >= kWarnIntervalNs) {
          last_warn_ts[slot] = now;
          std::cerr << "[lyenbot_sdk] WARNING: Motor slot " << slot << " (" << mapping->joint_name
                    << "): Target position " << original_q << " exceeds limits ["
                    << mapping->q_min << ", " << mapping->q_max << "], clamped to " << q << std::endl;
        }
      }

      pending[slot].has_main = true;
      // 使能情况下不允许修改 Kp/Kd，主控帧只发位置 0x35。
      pending[slot].main = can_protocol::EncodeFastWriteF32(mapping->can_id, 0x35, q);
      pending[slot].allow_aux = true;
    }

    // 2) 根据最近反馈时间戳更新“主/辅反馈超时”诊断标志。
    for (int slot : slots) {
      uint64_t main_ts = 0;
      uint64_t aux_ts = 0;
      shared_.GetStateTimes(slot, &main_ts, &aux_ts);
      bool stale_main = main_ts == 0 || ((now > main_ts) && ((now - main_ts) > stale_main_ns));
      bool stale_aux = aux_ts == 0 || ((now > aux_ts) && ((now - aux_ts) > stale_aux_ns));
      shared_.SetFlag(slot, kFlagStaleMain, stale_main);
      shared_.SetFlag(slot, kFlagStaleAux, stale_aux);
    }

    // 3) 辅助帧分配（均匀分摊 + 本 tick 优先不同电机，不足则同 tick 内补齐）。
    if (aux_enabled && !slots.empty()) {
      const uint64_t kAuxMinGapNs = tick_period_ns;
      const size_t total_cmds = slots.size() * 6;
      static thread_local std::array<uint64_t, kBusCount> aux_tick_counter{};
      const size_t base = total_cmds / static_cast<size_t>(sync_ticks);
      const size_t rem = total_cmds % static_cast<size_t>(sync_ticks);
      const size_t tick_idx = aux_tick_counter[bus_index] % static_cast<size_t>(sync_ticks);
      const size_t cmds_this_tick = base + (tick_idx < rem ? 1 : 0);
      ++aux_tick_counter[bus_index];

      size_t added = 0;
      auto try_add_aux = [&](bool enforce_gap, bool allow_repeat) {
        size_t attempts = 0;
        while (added < cmds_this_tick && attempts < total_cmds * 3) {
          const size_t idx = aux_cursor_[bus_index] % total_cmds;
          const size_t slot_idx = idx / 6;
          const size_t cmd_idx = idx % 6;
          aux_cursor_[bus_index] = (aux_cursor_[bus_index] + 1) % total_cmds;
          ++attempts;

          int slot = slots[slot_idx];
          if (!allow_repeat && aux_assigned[slot]) {
            continue;
          }
          if (!pending[slot].allow_aux) {
            continue;
          }
          if (enforce_gap && now > last_aux_ts[slot] && (now - last_aux_ts[slot]) < kAuxMinGapNs) {
            continue;
          }
          const SlotMapping *mapping = shared_.GetSlotMapping(slot);
          if (!mapping) {
            continue;
          }
          MotorCmdSnapshot cmd;
          bool has_cmd = shared_.GetCmdSnapshot(slot, &cmd);
          bool desired_enable = has_cmd && (cmd.mode == 1);
          const bool in_transition = transition_tick[slot];
          switch (cmd_idx) {
            case 0:
              // 辅助帧 0x30：仅在“稳定使能状态”时发送；
              // 失能状态和状态切换 tick 内不再重复发送 0x30，避免与主控混叠。
              if (!desired_enable || in_transition) {
                continue;
              }
              pending[slot].aux_list.push_back(
                  can_protocol::EncodeFastWriteU8(mapping->can_id, 0x30, 1));
              shared_.SetEnableSent(slot, true);
              break;
            case 1:
              // 辅助帧 0x31：仅在“稳定使能状态”时发送；
              // 失能状态和状态切换 tick 内不再重复发送 0x31。
              if (!desired_enable || in_transition) {
                continue;
              }
              pending[slot].aux_list.push_back(
                  can_protocol::EncodeFastWriteU8(mapping->can_id, 0x31, 5));//pd模式
              break;
            case 2:
              pending[slot].aux_list.push_back(can_protocol::EncodeRead(mapping->can_id, 0x12));
              break;
            case 3:
              pending[slot].aux_list.push_back(can_protocol::EncodeRead(mapping->can_id, 0x15));
              break;
            case 4:
              pending[slot].aux_list.push_back(can_protocol::EncodeRead(mapping->can_id, 0x17));
              break;
            case 5:
              pending[slot].aux_list.push_back(can_protocol::EncodeRead(mapping->can_id, 0x18));
              break;
            default:
              break;
          }
          last_aux_ts[slot] = now;
          aux_assigned[slot] = true;
          ++added;
        }
      };

      // 阶段 1：优先满足“同一 tick 内不同电机”
      try_add_aux(true, false);
      // 阶段 2：不足则允许同一 tick 内重复电机补齐
      if (added < cmds_this_tick) {
        try_add_aux(false, true);
      }
    }

    // 4) 发送轮询：每轮每电机最多一帧，轮间等待 round_delay_us。
    bool has_pending = true;
    while (has_pending) {
      // Tick 内严格控制总时长：如果已经接近或超过本 tick 截止时间，则丢弃剩余帧并告警。
      const auto now_round = std::chrono::steady_clock::now();
      if (now_round >= deadline) {
        bool any_pending = false;
        for (int slot : slots) {
          if (pending[slot].has_main || !pending[slot].aux_list.empty()) {
            any_pending = true;
            break;
          }
        }
        if (any_pending) {
          std::cerr << "[lyenbot_sdk] WARNING: can bus " << bus_index
                    << " tick overrun, dropping remaining pending frames in this tick"
                    << std::endl;
        }
        break;
      }

      // 记录本轮开始时间（相对 tick 起点）。
      const auto round_start = std::chrono::steady_clock::now();
      round_start_offsets_us.push_back(
          std::chrono::duration_cast<std::chrono::microseconds>(round_start - t0).count());
      // 组装本轮发送队列：主控优先，其次辅助。
      std::vector<can_frame> frames;
      frames.reserve(slots.size());
      has_pending = false;
      for (int slot : slots) {
        if (pending[slot].has_main) {
          frames.push_back(pending[slot].main);
          pending[slot].has_main = false;
        } else if (!pending[slot].aux_list.empty()) {
          frames.push_back(pending[slot].aux_list.front());
          pending[slot].aux_list.erase(pending[slot].aux_list.begin());
        }
        if (pending[slot].has_main || !pending[slot].aux_list.empty()) {
          has_pending = true;
        }
      }
      if (frames.empty()) {
        break;
      }
      std::string err;
      if (!can_io::SendOrdered(can_fd_[bus_index], frames, &err)) {
        std::cerr << "[lyenbot_sdk] ERROR: can tx error bus=" << bus_index
                  << " err=" << err << std::endl;
      }
      // 记录每轮结束时间（相对 tick 起点）。
      const auto round_end = std::chrono::steady_clock::now();
      round_end_offsets_us.push_back(
          std::chrono::duration_cast<std::chrono::microseconds>(round_end - t0).count());
      // 每轮发送完成后都等待 round_delay_us（如接近截止时间则短等待到 deadline）。
      // 注意：即使这是最后一轮（has_pending=false），也应在进入下一个 tick 前等待。
      long long actual_wait_us = 0;
      if (round_delay_us > 0) {
        const auto before_sleep = std::chrono::steady_clock::now();
        const auto remaining_us = std::chrono::duration_cast<std::chrono::microseconds>(
            deadline - before_sleep).count();
        if (remaining_us > 0) {
          actual_wait_us = std::min<long long>(round_delay_us, remaining_us);
          std::this_thread::sleep_for(std::chrono::microseconds(actual_wait_us));
        }
      }
      round_wait_actual_us.push_back(actual_wait_us);
    }

    // 5) 进入下一个 tick（保证控制频率稳定）。
    // 1Hz 调试日志（便于对齐 candump 时间线）。
    const auto tick_end = std::chrono::steady_clock::now();
    if (tick_end - last_tick_log_time >= std::chrono::seconds(1)) {
      last_tick_log_time = tick_end;
      int outq_bytes = -1;
      std::string outq_err;
      if (!can_io::GetOutQueueBytes(can_fd_[bus_index], &outq_bytes, &outq_err)) {
        outq_bytes = -1;
      }
      const auto tick_end_us = std::chrono::duration_cast<std::chrono::microseconds>(
          tick_end.time_since_epoch()).count();
      const auto tick_elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
          tick_end - t0).count();
      std::ostringstream oss;
      oss << "[lyenbot_sdk] TICK bus=" << bus_index
          << " t0_us=" << t0_us
          << " tick_end_us=" << tick_end_us
          << " elapsed_us=" << tick_elapsed_us
          << " outq_bytes=" << outq_bytes
          << " outq_err=" << (outq_err.empty() ? "ok" : outq_err)
          << " round_start_offsets_us=[";
      for (size_t i = 0; i < round_start_offsets_us.size(); ++i) {
        if (i) {
          oss << ",";
        }
        oss << round_start_offsets_us[i];
      }
      oss << "]"
          << " round_end_offsets_us=[";
      for (size_t i = 0; i < round_end_offsets_us.size(); ++i) {
        if (i) {
          oss << ",";
        }
        oss << round_end_offsets_us[i];
      }
      oss << "]"
          << " round_wait_actual_us=[";
      for (size_t i = 0; i < round_wait_actual_us.size(); ++i) {
        if (i) {
          oss << ",";
        }
        oss << round_wait_actual_us[i];
      }
      oss << "]";
      //std::cerr << oss.str() << std::endl;
    }
    SleepUntil(t0 + tick_period);
  }
}


void MotorRuntime::HandleDecodedFrame(int, const can_protocol::Decoded &d, int slot) {
  // 按地址解析并更新共享缓存。
  switch (d.addr) {
    case 0x10: {
      float q = 0.0f;
      float dq = 0.0f;
      float tau = 0.0f;
      if (can_protocol::Parse0x10(d, &q, &dq, &tau)) {
        shared_.UpdateFrom0x10(slot, q, dq, tau);

      } else {
        // 解析失败时输出错误日志
        static thread_local std::array<int, kSlotCount> parse_fail_count{};
        if (parse_fail_count[slot]++ < 3) {
          std::cerr << "[lyenbot_sdk] ERROR: can rx 0x10 parse failed slot=" << slot
                    << " dlc=" << static_cast<int>(d.dlc) << std::endl;
        }
      }
      break;
    }
    case 0x12: {
      float vol = 0.0f;
      float current = 0.0f;
      if (can_protocol::Parse0x12(d, &vol, &current)) {
        shared_.UpdateFrom0x12(slot, vol, current);
      }
      break;
    }
    case 0x15: {
      float t_motor = 0.0f;
      float t_mos = 0.0f;
      if (can_protocol::Parse0x15(d, &t_motor, &t_mos)) {
        shared_.UpdateFrom0x15(slot, t_motor, t_mos);
      }
      break;
    }
    case 0x17: {
      uint32_t value = 0;
      if (can_protocol::Parse0x17HighEncoder(d, &value)) {
        shared_.UpdateFrom0x17(slot, value);
      }
      break;
    }
    case 0x18: {
      uint32_t value = 0;
      if (can_protocol::Parse0x18LowEncoder(d, &value)) {
        shared_.UpdateFrom0x18(slot, value);
      }
      break;
    }
    case 0x11: {
      uint32_t fault_bits = 0;
      if (can_protocol::Parse0x11(d, &fault_bits)) {
        shared_.UpdateFault(slot, fault_bits);
      }
      break;
    }
    case 0x01: {
      uint32_t value = 0;
      if (can_protocol::Parse0x01DeviceModel(d, &value)) {
        shared_.UpdateVerifyDeviceModel(slot, value);
      }
      break;
    }
    case 0x02: {
      uint32_t value = 0;
      if (can_protocol::Parse0x02Serial(d, &value)) {
        shared_.UpdateVerifySerial(slot, value);
      }
      break;
    }
    case 0x03: {
      uint32_t value = 0;
      if (can_protocol::Parse0x03Uid(d, &value)) {
        shared_.UpdateVerifyUid(slot, value);
      }
      break;
    }
    case 0x04: {
      uint32_t value = 0;
      if (can_protocol::Parse0x04HwVersion(d, &value)) {
        shared_.UpdateVerifyHwVersion(slot, value);
      }
      break;
    }
    case 0x05: {
      uint32_t value = 0;
      if (can_protocol::Parse0x05SwVersion(d, &value)) {
        shared_.UpdateVerifySwVersion(slot, value);
      }
      break;
    }
    case 0x06: {
      uint16_t value = 0;
      if (can_protocol::Parse0x06MotorModel(d, &value)) {
        shared_.UpdateVerifyMotorModel(slot, value);
      }
      break;
    }
    case 0x07: {
      uint32_t value = 0;
      if (can_protocol::Parse0x07BootloaderVersion(d, &value)) {
        shared_.UpdateVerifyBootloaderVersion(slot, value);
      }
      break;
    }
    case 0x19: {
      // 处理 0x19 地址的响应（绝对位置或 verify 参数）
      float q_0x19 = 0.0f;
      if (can_protocol::Parse0x19OutputPosition(d, &q_0x19)) {
        shared_.UpdateFrom0x19(slot, q_0x19);
      }
      break;
    }
    default:
      break;
  }
}

}  // namespace lyenbot_sdk
