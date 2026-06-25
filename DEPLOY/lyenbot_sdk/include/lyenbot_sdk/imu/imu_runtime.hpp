#ifndef LYENBOT_SDK_IMU_RUNTIME_HPP
#define LYENBOT_SDK_IMU_RUNTIME_HPP

#include <atomic>
#include <string>
#include <thread>

#include "lyenbot_sdk/config.hpp"
#include "lyenbot_sdk/shared_data.hpp"

namespace lyenbot_sdk {

class ImuRuntime {
 public:
  ImuRuntime() = default;

  bool Init(const ImuConfig &cfg, SharedData *shared, std::string *err);
  void Start();
  void Stop();

  // IIR 滤波器参数（可实时修改）
  static void SetFilterOrder(int order);   // 1–4
  static void SetFilterParams(float fc, float fs);

 private:
  void SerialRxLoop();  // 串口读取线程（生产者）：异步高频读取并解码。

  ImuConfig cfg_{};
  SharedData *shared_ = nullptr;
  std::atomic<bool> stop_{false};

  int serial_fd_ = -1;
  std::thread serial_rx_th_;

  // IIR 巴特沃斯低通滤波器状态（gyr xyz, acc xyz, rpy 共 9 通道）
  float filter_y1_[9] = {0};    // 1 阶：y[n-1]；2–4 阶：biquad y1
  float filter_1p_[9] = {0};    // 3 阶：1 级输出
  float filter_x1_[9] = {0};    // 2–4 阶 biquad：x1, x2, y2
  float filter_x2_[9] = {0};
  float filter_y2_[9] = {0};
  float filter_x1b_[9] = {0};   // 4 阶第二级
  float filter_x2b_[9] = {0};
  float filter_y1b_[9] = {0};
  float filter_y2b_[9] = {0};
};

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_IMU_RUNTIME_HPP
