#include "lyenbot_sdk/config.hpp"

#include <sstream>
#include <utility>
#include <cmath>

#include <yaml-cpp/yaml.h>

namespace lyenbot_sdk {

namespace {

std::string RequireNode(const YAML::Node &node, const char *key) {
  // 必填字段检查：缺失则返回错误描述。
  if (!node[key]) {
    std::ostringstream oss;
    oss << "missing required key: " << key;
    return oss.str();
  }
  return {};
}

bool ParseBool(const YAML::Node &node, const char *key, bool default_value) {
  // 读取可选布尔字段，缺失时返回默认值。
  if (!node[key]) {
    return default_value;
  }
  return node[key].as<bool>();
}

}  // namespace

bool LoadConfig(const std::string &path, SdkConfig *out, std::string *err) {
  if (!out) {
    if (err) {
      *err = "config output is null";
    }
    return false;
  }

  YAML::Node root;
  try {
    // 读取 YAML 文件，异常直接返回错误信息。
    root = YAML::LoadFile(path);
  } catch (const std::exception &e) {
    if (err) {
      *err = std::string("failed to load config: ") + e.what();
    }
    return false;
  }

  SdkConfig cfg;
  try {
    // DDS 配置（参考文件格式）：domain_id, cmd_topic, state_topic
    // use_crc32 为可选字段，不在参考文件中
    if (root["dds"]) {
      const auto dds = root["dds"];
      if (dds["domain_id"]) {
        cfg.dds.domain_id = dds["domain_id"].as<int>();
      }

      #ifdef UNITREE_SUPPORT

      if (dds["interface"]) {
        cfg.dds.interface = dds["interface"].as<std::string>();
      }
      if (dds["robot_id"]) {
        cfg.dds.robot_id = dds["robot_id"].as<int>();
      }
      if (dds["robot"]) {
        cfg.dds.robot = dds["robot"].as<std::string>();
      }

      #endif

      // 支持参考文件的 cmd_topic/state_topic 和旧格式 topic_cmd/topic_state
      if (dds["cmd_topic"]) {
        cfg.dds.cmd_topic = dds["cmd_topic"].as<std::string>();
      } else if (dds["topic_cmd"]) {
        cfg.dds.cmd_topic = dds["topic_cmd"].as<std::string>();
      }
      if (dds["state_topic"]) {
        cfg.dds.state_topic = dds["state_topic"].as<std::string>();
      } else if (dds["topic_state"]) {
        cfg.dds.state_topic = dds["topic_state"].as<std::string>();
      }
      // use_crc32 不在参考文件中，作为可选扩展字段
      cfg.dds.use_crc32 = ParseBool(dds, "use_crc32", true);  // 默认启用
      // IMU 主题配置。
      if (dds["imu_topic"]) {
        cfg.dds.imu_topic = dds["imu_topic"].as<std::string>();
      }
    }

    // IMU 配置。
    if (root["imu"]) {
      const auto imu = root["imu"];
      cfg.imu.enabled = ParseBool(imu, "enabled", false);
      if (imu["serial_port"]) {
        cfg.imu.serial_port = imu["serial_port"].as<std::string>();
      }
      if (imu["baud_rate"]) {
        cfg.imu.baud_rate = imu["baud_rate"].as<int>();
      }
    }

    // Safety 配置（参考文件格式）：控制/辅助频率与超时阈值。
    if (root["safety"]) {
      const auto safety = root["safety"];
      if (safety["cmd_timeout_ms"]) {
        cfg.safety.cmd_timeout_ms = safety["cmd_timeout_ms"].as<int>();
      }
      if (safety["state_timeout_ms"]) {
        cfg.safety.state_timeout_ms = safety["state_timeout_ms"].as<int>();
      }
      if (safety["control_hz"]) {
        cfg.safety.control_hz = safety["control_hz"].as<int>();
      }
    if (safety["round_delay_us"]) {
      cfg.safety.round_delay_us = safety["round_delay_us"].as<int>();
    }
    if (safety["aux_data_sync_ticks"]) {
      cfg.safety.aux_data_sync_ticks = safety["aux_data_sync_ticks"].as<int>();
    }
    cfg.safety.enable_aux = ParseBool(safety, "enable_aux", true);
    if (cfg.safety.aux_data_sync_ticks <= 0) {
      if (err) {
        *err = "aux_data_sync_ticks must be > 0";
      }
      return false;
    }
    }
    // 向后兼容：支持旧的 timing 块
  if (root["timing"]) {
    const auto timing = root["timing"];
    if (timing["control_hz"]) {
        cfg.safety.control_hz = timing["control_hz"].as<int>();
    }
    if (timing["round_delay_us"]) {
        cfg.safety.round_delay_us = timing["round_delay_us"].as<int>();
    }
    if (timing["aux_data_sync_ticks"]) {
        cfg.safety.aux_data_sync_ticks = timing["aux_data_sync_ticks"].as<int>();
    }
    cfg.safety.enable_aux = ParseBool(timing, "enable_aux", cfg.safety.enable_aux);
    if (cfg.safety.aux_data_sync_ticks <= 0) {
      if (err) {
        *err = "aux_data_sync_ticks must be > 0";
      }
      return false;
    }
    if (timing["cmd_timeout_ms"]) {
        cfg.safety.cmd_timeout_ms = timing["cmd_timeout_ms"].as<int>();
    }
    if (timing["state_stale_main_ms"]) {
        cfg.safety.state_timeout_ms = timing["state_stale_main_ms"].as<int>();
    }
    }

    // CAN 总线列表：支持参考文件的 can_buses 和旧格式 can.interfaces
    YAML::Node buses_node;
    if (root["can_buses"]) {
      buses_node = root["can_buses"];
    } else if (root["can"] && root["can"]["interfaces"]) {
      buses_node = root["can"]["interfaces"];
    } else {
    if (err) {
        *err = "missing can_buses or can.interfaces";
    }
    return false;
  }

    if (!buses_node.IsSequence()) {
    if (err) {
        *err = "can_buses must be a sequence";
    }
    return false;
  }

  size_t bus_index = 0;
    for (const auto &item : buses_node) {
    if (bus_index >= kBusCount) {
      if (err) {
          *err = "can_buses exceeds kBusCount";
      }
      return false;
    }
    std::string missing = RequireNode(item, "name");
    if (!missing.empty()) {
      if (err) {
        *err = missing;
      }
      return false;
    }
      CanBusConfig bus;
      bus.name = item["name"].as<std::string>();
    if (item["bitrate"]) {
        bus.bitrate = item["bitrate"].as<int>();
    }
      // 参考文件格式：can_buses 只有 name 和 bitrate
      // 扩展字段（向后兼容，可选）
    if (item["txqueuelen"]) {
        bus.txqueuelen = item["txqueuelen"].as<int>();
    }
    if (item["restart_ms"]) {
        bus.restart_ms = item["restart_ms"].as<int>();
    }
      // enabled 和 auto_setup 为可选字段，默认启用
      bus.enabled = ParseBool(item, "enabled", true);  // 参考文件中没有此字段，默认启用
      bus.auto_setup = ParseBool(item, "auto_setup", true);  // 参考文件中没有此字段，默认启用
    if (item["sndbuf_bytes"]) {
        bus.sndbuf_bytes = item["sndbuf_bytes"].as<int>();
    }
    if (item["rcvbuf_bytes"]) {
        bus.rcvbuf_bytes = item["rcvbuf_bytes"].as<int>();
    }

      cfg.can_buses[bus_index] = bus;
    cfg.can_defined[bus_index] = true;
      cfg.bus_name_to_index[bus.name] = static_cast<int>(bus_index);
    ++bus_index;
  }

  // 电机列表必须存在且为序列。
  if (!root["motors"]) {
    if (err) {
      *err = "missing motors";
    }
    return false;
  }
  auto motors = root["motors"];
  if (!motors.IsSequence()) {
    if (err) {
      *err = "motors must be a sequence";
    }
    return false;
  }

  std::array<bool, kSlotCount> slot_used{};
  for (const auto &item : motors) {
    MotorConfig motor;
    // motor 的 slot_index/bus/can_id 为必填字段（支持旧格式 slot）
    std::string missing;
    if (item["slot_index"]) {
      motor.slot_index = item["slot_index"].as<int>();
    } else if (item["slot"]) {
      motor.slot_index = item["slot"].as<int>();
    } else {
      if (err) {
        *err = "missing required key: slot_index or slot";
      }
      return false;
    }

    missing = RequireNode(item, "bus");
    if (!missing.empty()) {
      if (err) {
        *err = missing;
      }
      return false;
    }
    missing = RequireNode(item, "can_id");
    if (!missing.empty()) {
      if (err) {
        *err = missing;
      }
      return false;
    }

    if (motor.slot_index < 0 || motor.slot_index >= kSlotCount) {
      if (err) {
        *err = "motor slot_index out of range";
      }
      return false;
    }
    if (slot_used[motor.slot_index]) {
      if (err) {
        *err = "duplicate motor slot_index";
      }
      return false;
    }
    slot_used[motor.slot_index] = true;

    // 支持参考文件的 joint_name 和旧格式 joint
    if (item["joint_name"]) {
      motor.joint_name = item["joint_name"].as<std::string>();
    } else if (item["joint"]) {
      motor.joint_name = item["joint"].as<std::string>();
    }
    motor.bus = item["bus"].as<std::string>();

    // bus 必须在 can_buses 中定义，且启用。
    auto bus_it = cfg.bus_name_to_index.find(motor.bus);
    if (bus_it == cfg.bus_name_to_index.end()) {
      if (err) {
        *err = "motor.bus not found in can_buses";
      }
      return false;
    }
    motor.bus_index = bus_it->second;
    if (!cfg.can_buses[motor.bus_index].enabled) {
      if (err) {
        *err = "motor.bus is disabled";
      }
      return false;
    }

    motor.can_id = static_cast<uint16_t>(item["can_id"].as<int>());

    // 解析 limits 块（参考文件格式）
    if (item["limits"]) {
      auto limits = item["limits"];
      if (limits["q_min"]) {
        motor.limits.q_min = limits["q_min"].as<float>();
      }
      if (limits["q_max"]) {
        motor.limits.q_max = limits["q_max"].as<float>();
      }
      if (limits["dq_max"]) {
        motor.limits.dq_max = limits["dq_max"].as<float>();
      }
      if (limits["tau_max"]) {
        motor.limits.tau_max = limits["tau_max"].as<float>();
      }
    } else {
      // 向后兼容：支持直接在 motor 下写 q_min/q_max
    if (item["q_min"]) {
        motor.limits.q_min = item["q_min"].as<float>();
    }
    if (item["q_max"]) {
        motor.limits.q_max = item["q_max"].as<float>();
    }
    }

    // 解析 verify 块（参考文件格式）
    // 新格式：verify: { check: false, device_model: 0x0000, ... }
    // 旧格式：verify: { device_model: 0x0000, ... }
    if (item["verify"]) {
      auto verify = item["verify"];
      // 新格式：check 放在 verify 块内
      motor.check_verify_params_on_startup = ParseBool(verify, "check", false);
      if (verify["device_model"]) {
        motor.verify.device_model = verify["device_model"].as<uint32_t>();
      }
      if (verify["serial"]) {
        motor.verify.serial = verify["serial"].as<uint32_t>();
      }
      if (verify["uid"]) {
        motor.verify.uid = verify["uid"].as<uint32_t>();
      }
      if (verify["hw_version"]) {
        motor.verify.hw_version = verify["hw_version"].as<uint32_t>();
      }
      if (verify["sw_version"]) {
        motor.verify.sw_version = verify["sw_version"].as<uint32_t>();
      }
      if (verify["motor_model"]) {
        motor.verify.motor_model = verify["motor_model"].as<uint32_t>();
      }
      if (verify["bootloader_version"]) {
        motor.verify.bootloader_version = verify["bootloader_version"].as<uint32_t>();
      }
    } else if (item["expected"]) {
      // 向后兼容：支持旧的 expected 格式
      auto expected = item["expected"];
      if (expected["device_model"]) {
        motor.verify.device_model = expected["device_model"].as<uint32_t>();
      }
      if (expected["sn"]) {
        motor.verify.serial = expected["sn"].as<uint32_t>();
      } else if (expected["serial"]) {
        motor.verify.serial = expected["serial"].as<uint32_t>();
      }
      if (expected["uid"]) {
        motor.verify.uid = expected["uid"].as<uint32_t>();
      }
      if (expected["hw_version"]) {
        motor.verify.hw_version = expected["hw_version"].as<uint32_t>();
      }
      if (expected["sw_version"]) {
        motor.verify.sw_version = expected["sw_version"].as<uint32_t>();
      }
      if (expected["motor_model"]) {
        motor.verify.motor_model = expected["motor_model"].as<uint32_t>();
      }
      if (expected["bootloader_version"]) {
        motor.verify.bootloader_version = expected["bootloader_version"].as<uint32_t>();
      }
    }

    // 解析 startup_check 块（新格式）
    // 新格式：startup_check: { check: false, start_position: 0.0, start_angle_error_tolerance: 0.0872665, absolute_position_error_tolerance: 0.0349066 }
    if (item["startup_check"]) {
      auto startup_check = item["startup_check"];
      motor.check_initial_position_on_startup = ParseBool(startup_check, "check", false);
      if (startup_check["start_position"]) {
        motor.start_position = startup_check["start_position"].as<float>();
      }
      if (startup_check["start_angle_error_tolerance"]) {
        motor.start_angle_error_tolerance = startup_check["start_angle_error_tolerance"].as<float>();
      }
      if (startup_check["absolute_position_error_tolerance"]) {
        motor.absolute_position_error_tolerance = startup_check["absolute_position_error_tolerance"].as<float>();
      }
    } else {
      // 向后兼容：支持旧的分散字段格式
      if (item["start_position"]) {
        motor.start_position = item["start_position"].as<float>();
      }
      if (item["start_angle_error_tolerance"]) {
        motor.start_angle_error_tolerance = item["start_angle_error_tolerance"].as<float>();
      }
      if (item["absolute_position_error_tolerance"]) {
        motor.absolute_position_error_tolerance = item["absolute_position_error_tolerance"].as<float>();
      }
      motor.check_initial_position_on_startup = ParseBool(item, "check_initial_position_on_startup", false);
    }
    // 向后兼容：如果 verify 块没有 check 字段，则检查旧格式
    if (!item["verify"] || !item["verify"]["check"]) {
      if (item["check_verify_params_on_startup"]) {
        motor.check_verify_params_on_startup = ParseBool(item, "check_verify_params_on_startup", false);
      }
    }

    cfg.motors.push_back(motor);
  }

#ifdef UNITREE_SUPPORT
    // 解析 joystick 配置块
    if (root["joystick"]) {
        const auto joystick = root["joystick"];
        cfg.dds.joystick.use_joystick = joystick["use_joystick"].as<int>();
        if (joystick["joystick_type"]) {
            cfg.dds.joystick.joystick_type = joystick["joystick_type"].as<std::string>();
        }
        if (joystick["joystick_device"]) {
            cfg.dds.joystick.joystick_device = joystick["joystick_device"].as<std::string>();
        }
        if (joystick["joystick_bits"]) {
            cfg.dds.joystick.joystick_bits = joystick["joystick_bits"].as<int>();
        }
    }
#endif

  for (int slot = 0; slot < kSlotCount; ++slot) {
    cfg.motor_output_map[slot].slot = slot;
    cfg.motor_output_map[slot].scale = 1.0f;
    cfg.motor_output_map[slot].offset = 0.0f;
    cfg.motor_output_defined[slot] = false;
  }
  if (root["motor_output_map"]) {
    auto outputs = root["motor_output_map"];
    if (!outputs.IsSequence()) {
      if (err) {
        *err = "motor_output_map must be a sequence";
      }
      return false;
    }
    for (const auto &item : outputs) {
      if (!item["slot"]) {
        if (err) {
          *err = "motor_output_map missing slot";
        }
        return false;
      }
      int slot = item["slot"].as<int>();
      if (slot < 0 || slot >= kSlotCount) {
        if (err) {
          *err = "motor_output_map slot out of range";
        }
        return false;
      }
      auto &cfg_item = cfg.motor_output_map[slot];
      cfg_item.slot = slot;
      if (item["scale"]) {
        cfg_item.scale = item["scale"].as<float>();
      }
      if (item["offset"]) {
        cfg_item.offset = item["offset"].as<float>();
      }
      if (std::abs(cfg_item.scale) < 1e-9f) {
        if (err) {
          *err = "motor_output_map scale must be non-zero";
        }
        return false;
      }
      cfg.motor_output_defined[slot] = true;
    }
  }

    // 配置解析成功，输出结果并清空错误信息。
    *out = std::move(cfg);
    if (err) {
      err->clear();
    }
    return true;
  } catch (const YAML::Exception &e) {
    if (err) {
      *err = std::string("config parse error: ") + e.what();
    }
    return false;
  }
}

}  // namespace lyenbot_sdk
