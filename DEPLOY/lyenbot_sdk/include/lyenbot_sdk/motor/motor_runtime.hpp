#ifndef LYENBOT_SDK_MOTOR_RUNTIME_HPP
#define LYENBOT_SDK_MOTOR_RUNTIME_HPP

#include <array>
#include <atomic>
#include <string>
#include <thread>

#include "lyenbot_sdk/config.hpp"
#include "lyenbot_sdk/dds/dds_io.hpp"
#include "lyenbot_sdk/motor/can_io.hpp"
#include "lyenbot_sdk/motor/can_protocol.hpp"
#include "lyenbot_sdk/shared_data.hpp"

namespace lyenbot_sdk {

class MotorRuntime {
 public:
  MotorRuntime() = default;

  bool Init(const SdkConfig &cfg, std::string *err);
  void Start();
  void Stop();

  // 获取 SharedData 指针，供 IMU 运行时共享数据。
  SharedData* GetSharedData() { return &shared_; }

 private:
  void BusRxLoop(int bus_index);
  void BusTickLoop(int bus_index);
  void HandleDecodedFrame(int bus_index, const can_protocol::Decoded &d, int slot);
  bool PerformMotorChecks(std::string *err);

  SdkConfig cfg_{};
  SharedData shared_{};
  DdsBridge dds_{};
  std::array<int, kBusCount> can_fd_{{-1, -1, -1, -1}};
  std::array<std::thread, kBusCount> bus_rx_th_{};
  std::array<std::thread, kBusCount> bus_tick_th_{};
  std::atomic<bool> stop_{false};

  std::array<size_t, kBusCount> aux_cursor_{{0, 0, 0, 0}};
  std::array<uint64_t, kBusCount> aux_error_{{0, 0, 0, 0}};
};

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_MOTOR_RUNTIME_HPP
