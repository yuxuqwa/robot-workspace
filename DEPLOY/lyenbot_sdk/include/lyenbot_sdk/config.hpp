#ifndef LYENBOT_SDK_CONFIG_HPP
#define LYENBOT_SDK_CONFIG_HPP

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "lyenbot_sdk/types.hpp"

namespace lyenbot_sdk {

#ifdef UNITREE_SUPPORT
struct JoyStickConfig {
    int use_joystick = 0;
    std::string joystick_type = "xbox";
    std::string joystick_device = "/dev/input/js0";
    int joystick_bits = 16;
};
#endif

struct DdsConfig {
  int domain_id = 0;

#ifdef UNITREE_SUPPORT
  std::string interface;
  int robot_id;
  std::string robot;
  JoyStickConfig joystick;
#endif
  std::string cmd_topic = "rt/low_cmd";      // 参考文件格式：cmd_topic
  std::string state_topic = "rt/low_state";  // 参考文件格式：state_topic
  std::string imu_topic = "rt/imu_state";    // IMU 独立主题
  bool use_crc32 = true;  // 扩展字段，不在参考文件中，默认启用
};

struct SafetyConfig {
  int cmd_timeout_ms = 30;
  int state_timeout_ms = 20;
  int control_hz = 200;
  int aux_data_sync_ticks = 20;  // 辅助数据同步周期（主控制 tick 数）
  int round_delay_us = 500;  // 每轮发送后的等待时间（微秒）
  bool enable_aux = true;  // 是否启用辅助帧发送
};

struct ImuConfig {
  bool enabled = false;
  std::string serial_port = "/dev/ttyUSB0";
  int baud_rate = 921600;
};

struct CanBusConfig {
  std::string name;  // 参考文件格式：必需字段
  int bitrate = 1000000;  // 参考文件格式：必需字段
  // 以下为扩展字段（不在参考文件中，向后兼容）
  int txqueuelen = 2000;
  int restart_ms = 100;
  bool enabled = true;  // 扩展字段，参考文件中没有，默认启用
  bool auto_setup = true;  // 扩展字段，是否自动执行 ip link set 命令（调试时可设为 false）
  int sndbuf_bytes = 0;
  int rcvbuf_bytes = 0;
};

struct MotorLimits {
  float q_min = -3.14f;
  float q_max = 3.14f;
  float dq_max = 30.0f;
  float tau_max = 60.0f;
};

struct MotorVerify {
  uint32_t device_model = 0;
  uint32_t serial = 0;  // 参考文件使用 serial
  uint32_t uid = 0;
  uint32_t hw_version = 0;
  uint32_t sw_version = 0;
  uint32_t motor_model = 0;
  uint32_t bootloader_version = 0;
};

struct MotorConfig {
  int slot_index = -1;  // 参考文件格式：slot_index（必需）
  #ifdef UNITREE_SUPPORT
  int joint_id = -1;
  #endif
  std::string joint_name;  // 参考文件格式：joint_name（必需）
  std::string bus;  // 参考文件格式：bus（必需）
  int bus_index = -1;  // 运行时填充
  uint16_t can_id = 0;  // 参考文件格式：can_id（必需）
  MotorLimits limits;  // 参考文件格式：limits 对象（必需）
  MotorVerify verify;  // 参考文件格式：verify 对象（必需）
  // 扩展字段：初始位置检查和验证
  float start_position = 0.0f;  // 起始位置（rad），默认0
  float start_angle_error_tolerance = 5.0f * 3.14159265358979323846f / 180.0f;  // 允许的起始角度误差（rad），默认5度
  float absolute_position_error_tolerance = 2.0f * 3.14159265358979323846f / 180.0f;  // 允许绝对位置角度（0x10前两个字节）与（0x19）的误差（rad），默认2度
  bool check_initial_position_on_startup = false;  // 启动时是否检查电机位置状态，默认false
  bool check_verify_params_on_startup = false;  // 启动时是否检查电机verify中参数，默认false
};

struct MotorOutputConfig {
  int slot = -1;
  float scale = 1.0f;
  float offset = 0.0f;
};

struct SdkConfig {
  DdsConfig dds;
  SafetyConfig safety;
  ImuConfig imu;
  std::array<CanBusConfig, kBusCount> can_buses{};  // 参考文件使用 can_buses
  std::array<bool, kBusCount> can_defined{};
  std::vector<MotorConfig> motors;
  std::unordered_map<std::string, int> bus_name_to_index;
  std::array<MotorOutputConfig, kSlotCount> motor_output_map{};
  std::array<bool, kSlotCount> motor_output_defined{};

  // 向后兼容：提供 timing 访问器（映射到 safety）
  const SafetyConfig& timing() const { return safety; }
};

bool LoadConfig(const std::string &path, SdkConfig *out, std::string *err);

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_CONFIG_HPP
