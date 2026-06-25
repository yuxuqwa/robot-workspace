#pragma once

// Unitree SDK2 DDS 类型别名（使用 unitree_hg，因为支持 35 个电机）
#include <unitree/idl/hg/MotorCmd_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

namespace lyenbot_sdk {
namespace unitree_port {

// Unitree DDS 类型别名
using UnitreeMotorCmd = unitree_hg::msg::dds_::MotorCmd_;
using UnitreeMotorState = unitree_hg::msg::dds_::MotorState_;
using UnitreeIMUState = unitree_hg::msg::dds_::IMUState_;
using UnitreeLowCmd = unitree_hg::msg::dds_::LowCmd_;
using UnitreeLowState = unitree_hg::msg::dds_::LowState_;

}  // namespace unitree_port
}  // namespace lyenbot_sdk

