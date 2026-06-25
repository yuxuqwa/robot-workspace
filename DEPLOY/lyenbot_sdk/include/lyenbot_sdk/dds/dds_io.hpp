#ifndef LYENBOT_SDK_DDS_IO_HPP
#define LYENBOT_SDK_DDS_IO_HPP

#include <atomic>
#include <string>
#include <thread>

#include "lyenbot_sdk/config.hpp"
#include "lyenbot_sdk/shared_data.hpp"

namespace lyenbot_sdk {

class DdsBridge {
 public:
  DdsBridge() = default;

  bool Init(const DdsConfig &cfg, const SafetyConfig &timing, SharedData *shared, std::string *err);
  void Start();
  void Stop();

 private:
  void CmdRxLoop();
  void ImuStateTxLoop();
  void StateTxLoop();

  DdsConfig cfg_{};
  SafetyConfig timing_{};
  SharedData *shared_ = nullptr;
  std::atomic<bool> stop_{false};
  std::thread rx_th_;
  std::thread imu_tx_th_;
  std::thread tx_th_;

#ifdef UNITREE_SUPPORT
  void* context_ = nullptr;
#endif

};

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_DDS_IO_HPP
