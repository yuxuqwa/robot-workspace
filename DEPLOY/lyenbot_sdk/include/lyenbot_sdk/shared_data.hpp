#ifndef LYENBOT_SDK_SHARED_DATA_HPP
#define LYENBOT_SDK_SHARED_DATA_HPP

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "lyenbot_sdk/dds_types.hpp"
#include "lyenbot_sdk/types.hpp"

namespace lyenbot_sdk {

struct SlotMapping {
  int slot = -1;
  int bus_index = -1;
  uint16_t can_id = 0;
  std::string joint_name;
  #ifdef UNITREE_SUPPORT
  int joint_id = -1;
  #endif
  float q_min = -3.14f;
  float q_max = 3.14f;
};

struct MotorOutputMap {
  float scale = 1.0f;
  float offset = 0.0f;
};

struct MotorCmdSnapshot {
  // 200Hz 控制循环读取的快照：
  // 包含最新命令与“已下发的使能状态”，用于检测使能切换。
  bool has_cmd = false;
  uint8_t mode = 0;
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
  uint64_t ts_ns = 0;
  uint64_t seq = 0;
  bool last_enable_sent = false;
};

struct CmdCache {
  // 每个 slot 的命令缓存：DDS 接收线程写，CAN Tick 线程读。
  bool has_cmd = false;
  uint8_t mode = 0;
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
  uint64_t last_ts_ns = 0;
  uint64_t seq = 0;
  bool last_enable_sent = false;
};

struct StateCache {
  // 每个 slot 的状态缓存：CAN 接收线程写，DDS 发布线程读。
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float vol = 0.0f;
  float current = 0.0f;
  int16_t temp_motor_raw = 0;
  int16_t temp_mos_raw = 0;
  uint32_t fault_bits = 0;
  uint32_t encoder_high = 0;
  uint32_t encoder_low = 0;
  uint64_t last_main_ts_ns = 0;
  uint64_t last_aux_ts_ns = 0;
  uint32_t flags = 0;
  float q_0x19 = 0.0f;  // 0x19 地址读取的绝对位置
  uint64_t last_0x19_ts_ns = 0;
  // 版本/校验参数缓存（0x01-0x07）
  uint32_t verify_device_model = 0;
  uint32_t verify_serial = 0;
  uint32_t verify_uid = 0;
  uint32_t verify_hw_version = 0;
  uint32_t verify_sw_version = 0;
  uint32_t verify_motor_model = 0;
  uint32_t verify_bootloader_version = 0;
  uint32_t verify_valid_mask = 0;
};

struct ImuStateCache {
  // IMU 状态缓存：串口读取线程写，DDS 发布线程读。
  float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // [w, x, y, z]
  float gyroscope[3] = {0.0f, 0.0f, 0.0f};          // [x, y, z] rad/s
  float accelerometer[3] = {0.0f, 0.0f, 0.0f};      // [x, y, z] m/s²
  float rpy[3] = {0.0f, 0.0f, 0.0f};                // [roll, pitch, yaw] rad
  int16_t temperature = 0;
  uint64_t last_update_ns = 0;
  bool valid = false;
};


struct ParallelCmdCache {
  // 并联关节命令缓存：与电机命令字段保持一致。
  bool has_cmd = false;
  uint8_t mode = 0;
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
  uint64_t last_ts_ns = 0;
  uint64_t seq = 0;
};

struct ParallelStateCache {
  // 并联关节状态缓存：位置由解算得到，速度/力矩暂时沿用电机值。
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  uint64_t last_main_ts_ns = 0;
};

struct AnkleSlots {
  bool valid = false;
  bool left = false;
  int proximal_slot = -1;  // 近心端电机（0x05/0x25）
  int distal_slot = -1;    // 远心端电机（0x06/0x26）
  int pitch_slot = -1;     // 踝关节 Pitch 指令 slot（同 proximal）
  int roll_slot = -1;      // 踝关节 Roll 指令 slot（同 distal）
};

enum VerifyMask : uint32_t {
  kVerifyDeviceModel = 1u << 0,
  kVerifySerial = 1u << 1,
  kVerifyUid = 1u << 2,
  kVerifyHwVersion = 1u << 3,
  kVerifySwVersion = 1u << 4,
  kVerifyMotorModel = 1u << 5,
  kVerifyBootloaderVersion = 1u << 6,
};

class SharedData {
 public:
  SharedData();

  // 设置 slot 与 (bus, can_id) 的静态映射关系。
  void SetMappings(const std::vector<SlotMapping> &mappings);

  // DDS 侧：写入某个 slot 的最新命令与时间戳。
  void UpdateCmd(int slot, const dds_types::MotorCmd &cmd, uint64_t ts_ns);
  // DDS 侧：写入并联关节命令（PR 模式下使用）。
  void UpdateParallelCmd(int slot, const dds_types::MotorCmd &cmd, uint64_t ts_ns);
  // CAN 侧：读取命令快照，避免长时间持锁。
  bool GetCmdSnapshot(int slot, MotorCmdSnapshot *out) const;
  // CAN 侧：记录已经下发给电机的使能状态。
  void SetEnableSent(int slot, bool enabled);

  // CAN 侧：更新主反馈（0x10）。
  void UpdateFrom0x10(int slot, float q, float dq, float tau);
  // CAN 侧：更新并联关节状态（PR 模式下使用）。
  void UpdateParallelState(int slot, float q, float dq, float tau);
  // CAN 侧：更新辅助反馈（0x12）。
  void UpdateFrom0x12(int slot, float vol, float current);
  // CAN 侧：更新辅助反馈（0x15）。
  void UpdateFrom0x15(int slot, float t_motor, float t_mos);
  // CAN 侧：更新高速/低速编码器（0x17/0x18）。
  void UpdateFrom0x17(int slot, uint32_t value);
  void UpdateFrom0x18(int slot, uint32_t value);
  // CAN 侧：更新故障位（0x11 广播）。
  void UpdateFault(int slot, uint32_t fault_bits);
  // CAN 侧：更新 0x19 地址的绝对位置。
  void UpdateFrom0x19(int slot, float q);
  // CAN 侧：更新版本/校验参数（0x01-0x07）。
  void UpdateVerifyDeviceModel(int slot, uint32_t value);
  void UpdateVerifySerial(int slot, uint32_t value);
  void UpdateVerifyUid(int slot, uint32_t value);
  void UpdateVerifyHwVersion(int slot, uint32_t value);
  void UpdateVerifySwVersion(int slot, uint32_t value);
  void UpdateVerifyMotorModel(int slot, uint16_t value);
  void UpdateVerifyBootloaderVersion(int slot, uint32_t value);

  // 每个 slot 的诊断标志位，发布到 DDS LowState.reserve[0]。
  void SetFlag(int slot, MotorDiagFlags flag, bool value);
  // 读取时间戳，用于主/辅状态超时判断。
  bool GetStateTimes(int slot, uint64_t *main_ns, uint64_t *aux_ns) const;
  // 读取当前位置（用于初始化检查）
  bool GetCurrentPosition(int slot, float *q) const;
  // 读取电机状态（用于并联解算）
  bool GetMotorState(int slot, float *q, float *dq, float *tau) const;
  // 读取 0x19 位置（用于初始化检查）
  bool Get0x19Position(int slot, float *q) const;
  // 读取版本/校验参数（用于初始化检查）
  bool GetVerifyCache(int slot,
                      uint32_t *device_model,
                      uint32_t *serial,
                      uint32_t *uid,
                      uint32_t *hw_version,
                      uint32_t *sw_version,
                      uint32_t *motor_model,
                      uint32_t *bootloader_version,
                      uint32_t *valid_mask) const;

  // DDS 发布线程：将缓存状态组装成 LowState 消息。
  void SnapshotLowState(dds_types::LowState *out) const;

  // IMU 侧：更新 IMU 状态（由串口读取线程调用）。
  void UpdateImuState(const float quat[4], const float gyr[3],
                      const float acc[3], float roll, float pitch, float yaw,
                      int16_t temp);
  // DDS 发布线程：读取 IMU 状态快照。
  void SnapshotImuState(dds_types::IMUState *out) const;

  // PR/AB 模式切换（来自 DDS mode_pr）
  void UpdateModePr(uint8_t mode_pr);
  uint8_t ModePr() const;

  // 获取某条总线上的 slot 列表（供调度线程使用）。
  const std::vector<int> &BusSlots(int bus_index) const;
  // 将 (bus, can_id) 解析为 slot 索引。
  bool FindSlot(int bus_index, uint16_t can_id, int *slot) const;
  // 获取某个 slot 的映射元数据。
  const SlotMapping *GetSlotMapping(int slot) const;
  // 设置/读取 DDS 输出映射（scale/offset）。
  void SetMotorOutputMap(const std::array<MotorOutputMap, kSlotCount> &map,
                         const std::array<bool, kSlotCount> &defined);
  MotorOutputMap GetMotorOutputMap(int slot) const;
  // 获取踝关节槽位映射（left=true 表示左踝）。
  bool GetAnkleSlots(bool left, AnkleSlots *out) const;
  // 判断是否为踝关节电机 slot。
  bool IsAnkleSlot(int slot) const;

 private:
  // 重新设置映射前先清空缓存与派生结构。
  void ClearCache();

  std::array<SlotMapping, kSlotCount> slot_map_{};
  std::array<bool, kSlotCount> slot_present_{};
  std::array<CmdCache, kSlotCount> cmd_cache_{};
  std::array<StateCache, kSlotCount> state_cache_{};
  std::array<ParallelCmdCache, kSlotCount> parallel_cmd_cache_{};
  std::array<ParallelStateCache, kSlotCount> parallel_state_cache_{};
  mutable std::array<std::mutex, kSlotCount> slot_mu_{};

  std::array<std::vector<int>, kBusCount> bus_slots_{};
  std::array<std::unordered_map<uint16_t, int>, kBusCount> bus_can_to_slot_{};

  // IMU 数据缓存与互斥锁。
  mutable std::mutex imu_mu_;
  ImuStateCache imu_cache_;

  AnkleSlots ankle_left_{};
  AnkleSlots ankle_right_{};
  std::atomic<uint8_t> mode_pr_{0};
  std::array<MotorOutputMap, kSlotCount> motor_output_map_{};
};

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_SHARED_DATA_HPP
