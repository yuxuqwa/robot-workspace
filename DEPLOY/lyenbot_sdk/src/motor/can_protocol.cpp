#include "lyenbot_sdk/motor/can_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <linux/can.h>

namespace lyenbot_sdk {
namespace can_protocol {

namespace {

constexpr float kPi = 3.14159265358979323846f;

can_frame EncodeWithPayload(uint16_t can_id, uint8_t cmd, uint8_t addr,
                            const void *payload, size_t payload_len) {
  can_frame frame{};
  frame.can_id = can_id;
  frame.can_dlc = static_cast<uint8_t>(2 + payload_len);
  frame.data[0] = cmd;
  frame.data[1] = addr;
  if (payload && payload_len > 0) {
    std::memcpy(&frame.data[2], payload, payload_len);
  }
  return frame;
}

}  // namespace

can_frame EncodeWriteU8(uint16_t can_id, uint8_t addr, uint8_t value) {
  return EncodeWithPayload(can_id, 0x01, addr, &value, sizeof(uint8_t));
}

can_frame EncodeWriteU16(uint16_t can_id, uint8_t addr, uint16_t value) {
  return EncodeWithPayload(can_id, 0x01, addr, &value, sizeof(uint16_t));
}

can_frame EncodeWriteU32(uint16_t can_id, uint8_t addr, uint32_t value) {
  return EncodeWithPayload(can_id, 0x01, addr, &value, sizeof(uint32_t));
}

can_frame EncodeWriteI16(uint16_t can_id, uint8_t addr, int16_t value) {
  return EncodeWithPayload(can_id, 0x01, addr, &value, sizeof(int16_t));
}

can_frame EncodeWriteF32(uint16_t can_id, uint8_t addr, float value) {
  return EncodeWithPayload(can_id, 0x01, addr, &value, sizeof(float));
}

can_frame EncodeFastWriteU8(uint16_t can_id, uint8_t addr, uint8_t value) {
  return EncodeWithPayload(can_id, 0x05, addr, &value, sizeof(uint8_t));
}

can_frame EncodeFastWriteU16(uint16_t can_id, uint8_t addr, uint16_t value) {
  return EncodeWithPayload(can_id, 0x05, addr, &value, sizeof(uint16_t));
}

can_frame EncodeFastWriteU32(uint16_t can_id, uint8_t addr, uint32_t value) {
  return EncodeWithPayload(can_id, 0x05, addr, &value, sizeof(uint32_t));
}

can_frame EncodeFastWriteI16(uint16_t can_id, uint8_t addr, int16_t value) {
  return EncodeWithPayload(can_id, 0x05, addr, &value, sizeof(int16_t));
}

can_frame EncodeFastWriteF32(uint16_t can_id, uint8_t addr, float value) {
  return EncodeWithPayload(can_id, 0x05, addr, &value, sizeof(float));
}

can_frame EncodeRead(uint16_t can_id, uint8_t addr) {
  can_frame frame{};
  frame.can_id = can_id;
  frame.can_dlc = 2;
  // CMD=0x03 读请求，仅包含地址。
  frame.data[0] = 0x03;
  frame.data[1] = addr;
  return frame;
}

bool Decode(const can_frame &f, Decoded *out) {
  if (!out) {
    return false;
  }
  // 协议使用标准帧 ID（11-bit），屏蔽扩展位。
  out->can_id = static_cast<uint16_t>(f.can_id & CAN_SFF_MASK);
  out->dlc = f.can_dlc;
  std::copy(std::begin(f.data), std::end(f.data), out->data.begin());
  if (f.can_dlc < 2) {
    return false;
  }
  out->cmd = out->data[0];
  out->addr = out->data[1];
  return true;
}

bool ParseU8(const Decoded &d, uint8_t *value) {
  if (d.dlc < 3 || !value) {
    return false;
  }
  *value = d.data[2];
  return true;
}

bool ParseU16(const Decoded &d, uint16_t *value) {
  if (d.dlc < 4 || !value) {
    return false;
  }
  std::memcpy(value, &d.data[2], sizeof(uint16_t));
  return true;
}

bool ParseU32(const Decoded &d, uint32_t *value) {
  if (d.dlc < 6 || !value) {
    return false;
  }
  std::memcpy(value, &d.data[2], sizeof(uint32_t));
  return true;
}

bool ParseI16(const Decoded &d, int16_t *value) {
  if (d.dlc < 4 || !value) {
    return false;
  }
  std::memcpy(value, &d.data[2], sizeof(int16_t));
  return true;
}

bool ParseF32(const Decoded &d, float *value) {
  if (d.dlc < 6 || !value) {
    return false;
  }
  std::memcpy(value, &d.data[2], sizeof(float));
  return true;
}

bool Parse0x01DeviceModel(const Decoded &d, uint32_t *device_model) {
  return ParseU32(d, device_model);
}

bool Parse0x02Serial(const Decoded &d, uint32_t *serial) {
  return ParseU32(d, serial);
}

bool Parse0x03Uid(const Decoded &d, uint32_t *uid) {
  return ParseU32(d, uid);
}

bool Parse0x04HwVersion(const Decoded &d, uint32_t *hw_version) {
  return ParseU32(d, hw_version);
}

bool Parse0x05SwVersion(const Decoded &d, uint32_t *sw_version) {
  return ParseU32(d, sw_version);
}

bool Parse0x06MotorModel(const Decoded &d, uint16_t *motor_model) {
  return ParseU16(d, motor_model);
}

bool Parse0x07BootloaderVersion(const Decoded &d, uint32_t *bootloader_version) {
  return ParseU32(d, bootloader_version);
}

bool Parse0x10(const Decoded &d, float *q, float *dq, float *tau) {
  if (d.dlc < 8 || !q || !dq || !tau) {
    return false;
  }
  // 帧布局：data[2..7] 为 int16 的 q/dq/tau，小端序。
  int16_t raw_q = 0;
  int16_t raw_dq = 0;
  int16_t raw_tau = 0;
  std::memcpy(&raw_q, &d.data[2], sizeof(int16_t));
  std::memcpy(&raw_dq, &d.data[4], sizeof(int16_t));
  std::memcpy(&raw_tau, &d.data[6], sizeof(int16_t));

  // 协议缩放：q=raw/32768*2pi，dq=raw/32768*1000，tau=raw*0.01。
  *q = static_cast<float>(raw_q) / 32768.0f * 2.0f * kPi;
  *dq = static_cast<float>(raw_dq) / 32768.0f * 1000.0f;
  *tau = static_cast<float>(raw_tau) * 0.01f;
  return true;
}

bool Parse0x12(const Decoded &d, float *vol, float *current) {
  if (d.dlc < 6 || !vol || !current) {
    return false;
  }
  // 帧布局：data[2..5] 为 int16 电压/电流，缩放 0.01。
  int16_t raw_v = 0;
  int16_t raw_i = 0;
  std::memcpy(&raw_v, &d.data[2], sizeof(int16_t));
  std::memcpy(&raw_i, &d.data[4], sizeof(int16_t));
  *vol = static_cast<float>(raw_v) * 0.01f;
  *current = static_cast<float>(raw_i) * 0.01f;
  return true;
}

bool Parse0x15(const Decoded &d, float *t_motor, float *t_mos) {
  if (d.dlc < 6 || !t_motor || !t_mos) {
    return false;
  }
  // 帧布局：data[2..5] 为 int16 电机/驱动温度，缩放 0.01。
  int16_t raw_motor = 0;
  int16_t raw_mos = 0;
  std::memcpy(&raw_motor, &d.data[2], sizeof(int16_t));
  std::memcpy(&raw_mos, &d.data[4], sizeof(int16_t));
  *t_motor = static_cast<float>(raw_motor) * 0.01f;
  *t_mos = static_cast<float>(raw_mos) * 0.01f;
  return true;
}

bool Parse0x11(const Decoded &d, uint32_t *fault_bits) {
  if (d.dlc < 6 || !fault_bits) {
    return false;
  }
  // 帧布局：data[2..5] 为 uint32 故障位（非零时广播）。
  uint32_t raw = 0;
  std::memcpy(&raw, &d.data[2], sizeof(uint32_t));
  *fault_bits = raw;
  return true;
}

bool Parse0x13Id(const Decoded &d, float *id) {
  return ParseF32(d, id);
}

bool Parse0x14Iq(const Decoded &d, float *iq) {
  return ParseF32(d, iq);
}

bool Parse0x16ElecAngleDeg(const Decoded &d, float *angle_deg) {
  float raw = 0.0f;
  if (!ParseF32(d, &raw) || !angle_deg) {
    return false;
  }
  *angle_deg = raw * 360.0f;
  return true;
}

bool Parse0x17HighEncoder(const Decoded &d, uint32_t *value) {
  return ParseU32(d, value);
}

bool Parse0x18LowEncoder(const Decoded &d, uint32_t *value) {
  return ParseU32(d, value);
}

bool Parse0x19OutputPosition(const Decoded &d, float *q) {
  // 0x19 输出轴位置为 float (rad)
  return ParseF32(d, q);
}

bool Parse0x1ALimitEnabled(const Decoded &d, float *enabled) {
  return ParseF32(d, enabled);
}

}  // namespace can_protocol
}  // namespace lyenbot_sdk
