#ifndef LYENBOT_SDK_DDS_TYPES_HPP
#define LYENBOT_SDK_DDS_TYPES_HPP

#if defined(MOTOR_SDK_USE_ROS2_TYPES)
#include "lyenbot.hpp"
#else
#include "lyenbot_lowlevel.hpp"
#endif

namespace lyenbot_sdk {
namespace dds_types {

using MotorCmd = ::lyenbot_sdk::msg::dds_::MotorCmd_;
using MotorState = ::lyenbot_sdk::msg::dds_::MotorState_;
using IMUState = ::lyenbot_sdk::msg::dds_::IMUState_;
using LowCmd = ::lyenbot_sdk::msg::dds_::LowCmd_;
using LowState = ::lyenbot_sdk::msg::dds_::LowState_;

}  // namespace dds_types
}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_DDS_TYPES_HPP
