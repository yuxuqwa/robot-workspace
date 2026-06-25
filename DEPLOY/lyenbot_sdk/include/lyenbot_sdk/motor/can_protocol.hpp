#ifndef LYENBOT_SDK_MOTOR_CAN_PROTOCOL_HPP
#define LYENBOT_SDK_MOTOR_CAN_PROTOCOL_HPP

#include <array>
#include <cstdint>

#include <linux/can.h>

namespace lyenbot_sdk {
namespace can_protocol {

struct Decoded {
  uint16_t can_id = 0;
  uint8_t cmd = 0;
  uint8_t addr = 0;
  std::array<uint8_t, 8> data{};
  int dlc = 0;
};

// 基础读写/快写封包（小端序）
can_frame EncodeWriteU8(uint16_t can_id, uint8_t addr, uint8_t value);
can_frame EncodeWriteU16(uint16_t can_id, uint8_t addr, uint16_t value);
can_frame EncodeWriteU32(uint16_t can_id, uint8_t addr, uint32_t value);
can_frame EncodeWriteI16(uint16_t can_id, uint8_t addr, int16_t value);
can_frame EncodeWriteF32(uint16_t can_id, uint8_t addr, float value);

can_frame EncodeFastWriteU8(uint16_t can_id, uint8_t addr, uint8_t value);
can_frame EncodeFastWriteU16(uint16_t can_id, uint8_t addr, uint16_t value);
can_frame EncodeFastWriteU32(uint16_t can_id, uint8_t addr, uint32_t value);
can_frame EncodeFastWriteI16(uint16_t can_id, uint8_t addr, int16_t value);
can_frame EncodeFastWriteF32(uint16_t can_id, uint8_t addr, float value);
can_frame EncodeRead(uint16_t can_id, uint8_t addr);

bool Decode(const can_frame &f, Decoded *out);

// 基础解包（按数据类型解析）
bool ParseU8(const Decoded &d, uint8_t *value);
bool ParseU16(const Decoded &d, uint16_t *value);
bool ParseU32(const Decoded &d, uint32_t *value);
bool ParseI16(const Decoded &d, int16_t *value);
bool ParseF32(const Decoded &d, float *value);

// 版本信息（0x01-0x07）
bool Parse0x01DeviceModel(const Decoded &d, uint32_t *device_model);
bool Parse0x02Serial(const Decoded &d, uint32_t *serial);
bool Parse0x03Uid(const Decoded &d, uint32_t *uid);
bool Parse0x04HwVersion(const Decoded &d, uint32_t *hw_version);
bool Parse0x05SwVersion(const Decoded &d, uint32_t *sw_version);
bool Parse0x06MotorModel(const Decoded &d, uint16_t *motor_model);
bool Parse0x07BootloaderVersion(const Decoded &d, uint32_t *bootloader_version);

// 状态信息（0x10-0x1A）
bool Parse0x10(const Decoded &d, float *q, float *dq, float *tau);
bool Parse0x12(const Decoded &d, float *vol, float *current);
bool Parse0x15(const Decoded &d, float *t_motor, float *t_mos);
bool Parse0x11(const Decoded &d, uint32_t *fault_bits);
bool Parse0x13Id(const Decoded &d, float *id);
bool Parse0x14Iq(const Decoded &d, float *iq);
bool Parse0x16ElecAngleDeg(const Decoded &d, float *angle_deg);
bool Parse0x17HighEncoder(const Decoded &d, uint32_t *value);
bool Parse0x18LowEncoder(const Decoded &d, uint32_t *value);
bool Parse0x19OutputPosition(const Decoded &d, float *q);
bool Parse0x1ALimitEnabled(const Decoded &d, float *enabled);

}  // namespace can_protocol
}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_MOTOR_CAN_PROTOCOL_HPP
