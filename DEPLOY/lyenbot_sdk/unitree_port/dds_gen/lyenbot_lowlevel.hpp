#pragma once

#include <unitree/idl/hg/MotorCmd_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

namespace lyenbot_sdk
{
namespace msg
{
namespace dds_
{

using unitree_hg::msg::dds_::MotorCmd_;
using unitree_hg::msg::dds_::LowCmd_;
using unitree_hg::msg::dds_::MotorState_;
using unitree_hg::msg::dds_::LowState_;
using unitree_hg::msg::dds_::IMUState_;

}
}  // namespace msg
}  // namespace lyenbot_sdk
