#ifndef LYENBOT_SDK_MOTOR_CAN_IO_HPP
#define LYENBOT_SDK_MOTOR_CAN_IO_HPP

#include <string>
#include <vector>

#include <linux/can.h>

#include "lyenbot_sdk/config.hpp"

namespace lyenbot_sdk {
namespace can_io {

bool SetupInterface(const CanBusConfig &cfg, std::string *err);
int OpenSocket(const std::string &ifname, std::string *err);
bool SetSocketOptions(int fd, int sndbuf_bytes, int rcvbuf_bytes, std::string *err);
bool SendBatch(int fd, const std::vector<can_frame> &frames, std::string *err);
bool SendOrdered(int fd, const std::vector<can_frame> &frames, std::string *err);
bool ReadFrame(int fd, can_frame *out, std::string *err);
bool GetOutQueueBytes(int fd, int *out_bytes, std::string *err);
bool GetOutQueueBytes(int fd, int *out_bytes, std::string *err);

}  // namespace can_io
}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_MOTOR_CAN_IO_HPP
