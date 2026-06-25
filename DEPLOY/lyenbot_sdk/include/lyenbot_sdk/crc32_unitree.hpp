#ifndef LYENBOT_SDK_CRC32_UNITREE_HPP
#define LYENBOT_SDK_CRC32_UNITREE_HPP

#include <cstddef>
#include <cstdint>

#include "lyenbot_sdk/dds_types.hpp"

namespace lyenbot_sdk {
namespace crc32_unitree {

uint32_t ComputeCore(const uint32_t *data, size_t len_words);

uint32_t ComputeLowCmd(const dds_types::LowCmd &cmd);
uint32_t ComputeLowState(const dds_types::LowState &state);

}  // namespace crc32_unitree
}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_CRC32_UNITREE_HPP
