#ifndef LYENBOT_SDK_TYPES_HPP
#define LYENBOT_SDK_TYPES_HPP

#include <chrono>
#include <cstdint>
#include <thread>

namespace lyenbot_sdk {

constexpr int kSlotCount = 35;
constexpr int kBusCount = 4;

enum MotorDiagFlags : uint32_t {
  kFlagPresent = 1u << 0,
  kFlagCmdTimeout = 1u << 1,
  kFlagStaleMain = 1u << 2,
  kFlagStaleAux = 1u << 3,
  kFlagFault = 1u << 4,
  kFlagBusOff = 1u << 5,
  kFlagMismatch = 1u << 6,
};

enum class MotorLifecycleState {
  INIT,
  OK,
  OFFLINE,
  FAULT,
  MISMATCH,
};

inline uint64_t NowNs() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

inline void SleepUntil(std::chrono::steady_clock::time_point tp) {
  std::this_thread::sleep_until(tp);
}

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_TYPES_HPP
