#include "lyenbot_sdk/crc32_unitree.hpp"

#include <type_traits>

namespace lyenbot_sdk {
namespace crc32_unitree {

uint32_t ComputeCore(const uint32_t *data, size_t len_words) {
  // Unitree CRC32 实现（逐位运算，多项式 0xEDB88320）。
  // 以 32-bit word 为单位处理，行为与参考 SDK 对齐。
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len_words; ++i) {
    uint32_t x = data[i];
    for (int bit = 0; bit < 32; ++bit) {
      uint32_t mix = (crc ^ x) & 0x1u;
      crc >>= 1;
      if (mix) {
        crc ^= 0xEDB88320u;
      }
      x >>= 1;
    }
  }
  return crc;
}

namespace {

template <typename T>
uint32_t ComputeMessage(const T &msg) {
  static_assert(std::is_standard_layout<T>::value, "CRC requires standard layout type");
  static_assert(sizeof(T) % 4 == 0, "CRC expects 32-bit aligned size");
  // CRC 覆盖消息的所有 32-bit word，最后一个 word（crc 字段）除外。
  constexpr size_t kWords = (sizeof(T) / 4) - 1;
  const auto *ptr = reinterpret_cast<const uint32_t *>(&msg);
  return ComputeCore(ptr, kWords);
}

}  // namespace

uint32_t ComputeLowCmd(const dds_types::LowCmd &cmd) {
  return ComputeMessage(cmd);
}

uint32_t ComputeLowState(const dds_types::LowState &state) {
  return ComputeMessage(state);
}

}  // namespace crc32_unitree
}  // namespace lyenbot_sdk
