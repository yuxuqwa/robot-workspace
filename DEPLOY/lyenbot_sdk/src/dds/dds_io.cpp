#include "lyenbot_sdk/dds/dds_io.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>

#include "lyenbot_sdk/crc32_unitree.hpp"
#include "lyenbot_sdk/dds_types.hpp"
#include "lyenbot_sdk/motor/ankle_kinematics.hpp"
#include "lyenbot_sdk/types.hpp"

#if MOTOR_SDK_ENABLE_DDS
#include <dds/dds.hpp>
#endif

namespace lyenbot_sdk {

#if MOTOR_SDK_ENABLE_DDS
struct DdsContext {
  dds::domain::DomainParticipant participant;
  dds::pub::Publisher publisher;
  dds::sub::Subscriber subscriber;
  dds::topic::Topic<dds_types::LowCmd> cmd_topic;
  dds::topic::Topic<dds_types::LowState> state_topic;
  dds::topic::Topic<dds_types::IMUState> imu_topic;
  dds::sub::DataReader<dds_types::LowCmd> reader;
  dds::pub::DataWriter<dds_types::LowState> writer;
  dds::pub::DataWriter<dds_types::IMUState> imu_writer;

  explicit DdsContext(const DdsConfig &cfg)
      : participant(cfg.domain_id),
        publisher(participant),
        subscriber(participant),
        cmd_topic(participant, cfg.cmd_topic),
        state_topic(participant, cfg.state_topic),
        imu_topic(participant, cfg.imu_topic),
        reader(subscriber, cmd_topic),
        writer(publisher, state_topic),
        imu_writer(publisher, imu_topic) {}
};
#endif

bool DdsBridge::Init(const DdsConfig &cfg, const SafetyConfig &timing, SharedData *shared, std::string *err) {
  if (!shared) {
    if (err) {
      *err = "shared data is null";
    }
    return false;
  }
  cfg_ = cfg;
  timing_ = timing;
  shared_ = shared;
  if (err) {
    err->clear();
  }
  return true;
}

void DdsBridge::Start() {
  stop_.store(false);
  // 三个专用线程：命令接收 + IMU 状态发布（20Hz）+ 总状态发布（200Hz）。
  rx_th_ = std::thread(&DdsBridge::CmdRxLoop, this);
  imu_tx_th_ = std::thread(&DdsBridge::ImuStateTxLoop, this);
  tx_th_ = std::thread(&DdsBridge::StateTxLoop, this);
}

void DdsBridge::Stop() {
  stop_.store(true);
  if (rx_th_.joinable()) {
    rx_th_.join();
  }
  if (imu_tx_th_.joinable()) {
    imu_tx_th_.join();
  }
  if (tx_th_.joinable()) {
    tx_th_.join();
  }
}

void DdsBridge::CmdRxLoop() {
#if MOTOR_SDK_ENABLE_DDS
  // DDS 命令接收线程启动（静默模式，不输出日志）
  // 每个 DDS 线程独立持有实体，避免跨线程访问 DDS 对象。
  DdsContext ctx(cfg_);
  uint64_t bad_crc_count = 0;
  while (!stop_.load()) {
    auto samples = ctx.reader.take();
    for (const auto &sample : samples) {
      if (!sample.info().valid()) {
        continue;
      }
      const auto &msg = sample.data();
      // 可选 CRC32 校验：丢弃校验失败的报文。
      if (cfg_.use_crc32) {
        const uint32_t crc = crc32_unitree::ComputeLowCmd(msg);
        if (crc != msg.crc()) {
          ++bad_crc_count;
          // 仅在错误时输出日志（每100次输出一次）
          if (bad_crc_count % 100 == 1) {
            std::cerr << "[lyenbot_sdk] ERROR: dds cmd crc mismatch count=" << bad_crc_count
                      << " expect=" << crc << " got=" << msg.crc() << std::endl;
          }
          continue;
        }
      }

      shared_->UpdateModePr(msg.mode_pr());
      // 将 35 路 motor_cmd 统一打时间戳写入缓存，便于超时判断。
      const uint64_t now = NowNs();
      if (msg.mode_pr() == 0) {
        AnkleSlots left;
        AnkleSlots right;
        shared_->GetAnkleSlots(true, &left);
        shared_->GetAnkleSlots(false, &right);
        std::array<bool, kSlotCount> handled{};
        auto handle_ankle = [&](const AnkleSlots &group) {
          if (!group.valid) {
            return;
          }
          handled[group.pitch_slot] = true;
          handled[group.roll_slot] = true;
          auto pitch_cmd = msg.motor_cmd()[group.pitch_slot];
          auto roll_cmd = msg.motor_cmd()[group.roll_slot];
          const auto pitch_map = shared_->GetMotorOutputMap(group.pitch_slot);
          const auto roll_map = shared_->GetMotorOutputMap(group.roll_slot);
          pitch_cmd.q(pitch_cmd.q() * pitch_map.scale + pitch_map.offset);
          roll_cmd.q(roll_cmd.q() * roll_map.scale + roll_map.offset);
          shared_->UpdateParallelCmd(group.pitch_slot, pitch_cmd, now);
          shared_->UpdateParallelCmd(group.roll_slot, roll_cmd, now);

          static AnkleKinematicsSolver solver;
          AnkleInput in{};
          in.left = group.left;
          in.pitch = pitch_cmd.q();
          in.roll = roll_cmd.q();
          AnkleMotorOutput out{};
          if (solver.Solve(SolveMode::kAnalytic, in, &out)) {
            auto motor_pitch_cmd = pitch_cmd;
            auto motor_roll_cmd = roll_cmd;
            float motor_pitch = out.proximal;
            float motor_roll = out.distal;
            motor_pitch_cmd.q(motor_pitch);
            motor_roll_cmd.q(motor_roll);
            shared_->UpdateCmd(group.pitch_slot, motor_pitch_cmd, now);
            shared_->UpdateCmd(group.roll_slot, motor_roll_cmd, now);
          }
        };

        handle_ankle(left);
        handle_ankle(right);

        for (int slot = 0; slot < kSlotCount; ++slot) {
          if (handled[slot]) {
            continue;
          }
          auto cmd = msg.motor_cmd()[slot];
          const auto map = shared_->GetMotorOutputMap(slot);
          cmd.q(cmd.q() * map.scale + map.offset);
          shared_->UpdateCmd(slot, cmd, now);
        }
      } else {
        for (int slot = 0; slot < kSlotCount; ++slot) {
          auto cmd = msg.motor_cmd()[slot];
          const auto map = shared_->GetMotorOutputMap(slot);
          cmd.q(cmd.q() * map.scale + map.offset);
          shared_->UpdateCmd(slot, cmd, now);
        }
      }
      // 正常命令接收（静默模式，不输出日志）
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
#else
  while (!stop_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
#endif
}

void DdsBridge::ImuStateTxLoop() {
#if MOTOR_SDK_ENABLE_DDS
  // DDS IMU 状态发布线程：20Hz 固定频率。
  DdsContext ctx(cfg_);
  const int imu_hz = 20;
  const auto period = std::chrono::microseconds(1000000 / imu_hz);

  while (!stop_.load()) {
    const auto t0 = std::chrono::steady_clock::now();
    // 从 SharedData 读取最新 IMU 数据。
    dds_types::IMUState msg;
    shared_->SnapshotImuState(&msg);

    // 发布 IMUState 消息。
    ctx.imu_writer.write(msg);

    // 使用高精度定时器维持稳定的 20Hz 频率。
    SleepUntil(t0 + period);
  }
#else
  while (!stop_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
#endif
}

void DdsBridge::StateTxLoop() {
#if MOTOR_SDK_ENABLE_DDS
  // DDS 状态发布线程启动（静默模式，不输出日志）
  DdsContext ctx(cfg_);
  const int control_hz = std::max(1, timing_.control_hz);
  const auto period = std::chrono::microseconds(1000000 / control_hz);
  uint32_t tick = 0;
  while (!stop_.load()) {
    const auto t0 = std::chrono::steady_clock::now();
    // 组装 LowState 快照；未使用字段保持为 0。
    dds_types::LowState msg;
    shared_->SnapshotLowState(&msg);
    msg.tick(++tick);
    // CRC32 覆盖除 crc 字段以外的所有字段。
    if (cfg_.use_crc32) {
      msg.crc(crc32_unitree::ComputeLowState(msg));
    } else {
      msg.crc(0);
    }
    ctx.writer.write(msg);
    SleepUntil(t0 + period);
  }
#else
  while (!stop_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
#endif
}

}  // namespace lyenbot_sdk
