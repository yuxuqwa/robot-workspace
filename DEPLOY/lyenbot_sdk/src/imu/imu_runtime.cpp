#include "lyenbot_sdk/imu/imu_runtime.hpp"

#include <poll.h>
#include <cstring>
#include <sstream>
#include <cmath>
#include <iomanip>
#include <iostream>

#include "lyenbot_sdk/imu/imu_io.hpp"
#include "lyenbot_sdk/types.hpp"

extern "C" {
#include "lyenbot_sdk/imu/hipnuc/hipnuc_dec.h"
}

namespace lyenbot_sdk {

namespace {
constexpr float DEG_TO_RAD = 0.0174532925199433f;
constexpr float GRAVITY = 9.8f;
}  // namespace

bool ImuRuntime::Init(const ImuConfig &cfg, SharedData *shared, std::string *err) {
  if (!shared) {
    if (err) {
      *err = "shared data is null";
    }
    return false;
  }
  
  cfg_ = cfg;
  shared_ = shared;
  
  if (!cfg_.enabled) {
    if (err) {
      err->clear();
    }
    return true;  // IMU 未启用，返回成功。
  }
  
  std::string err_buf;
  serial_fd_ = imu_io::OpenSerialPort(cfg_.serial_port, cfg_.baud_rate, &err_buf);
  if (serial_fd_ < 0) {
    if (err) {
      *err = "failed to open IMU serial port: " + err_buf;
    }
    return false;
  }
  
  if (err) {
    err->clear();
  }
  return true;
}

void ImuRuntime::Start() {
  if (!cfg_.enabled || serial_fd_ < 0) {
    return;
  }
  stop_.store(false);
  serial_rx_th_ = std::thread(&ImuRuntime::SerialRxLoop, this);
}

void ImuRuntime::Stop() {
  stop_.store(true);
  if (serial_rx_th_.joinable()) {
    serial_rx_th_.join();
  }
  if (serial_fd_ >= 0) {
    imu_io::CloseSerialPort(serial_fd_);
    serial_fd_ = -1;
  }
}

void ImuRuntime::SerialRxLoop() {
  // 串口读取线程：异步高频（硬件发送频率 200Hz - 500Hz）。
  // 使用 poll() 避免阻塞，实现实时性。
  static hipnuc_raw_t raw;
  uint8_t buf[1024];

  while (!stop_.load()) {
    struct pollfd p;
    p.fd = serial_fd_;
    p.events = POLLIN;
    int rpoll = poll(&p, 1, 10);  // 10ms 超时
    if (rpoll <= 0) {
      continue;
    }

    std::string err;
    int n = imu_io::ReadSerialData(serial_fd_, buf, sizeof(buf), &err);
    if (n < 0) {
      if (!err.empty()) {
        std::cerr << "[lyenbot_sdk] ERROR: IMU serial read error: " << err << std::endl;
      }
      continue;
    }
    if (n == 0) {
      continue;  // 没有数据。
    }

    // 逐字节解析 HIPNUC 协议。
    for (int i = 0; i < n; ++i) {
      int rev = hipnuc_input(&raw, buf[i]);
      if (rev == 1) {  // 完整数据包
        float quat_final[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float gyr_final[3] = {0.0f, 0.0f, 0.0f};
        float acc_final[3] = {0.0f, 0.0f, 0.0f};
        float roll_new = 0.0f;
        float pitch_new = 0.0f;
        float yaw_new = 0.0f;
        int16_t temp = 0;
        bool valid = false;

        if (raw.hi91.tag == 0x91) {
          // HI91 数据包：浮点型 IMU 数据。
          // HIPNUC 四元数顺序为 [w, x, y, z]，对齐存储。
          quat_final[0] = raw.hi91.quat[0];  // w
          quat_final[1] = raw.hi91.quat[1];  // x
          quat_final[2] = raw.hi91.quat[2];  // y
          quat_final[3] = raw.hi91.quat[3];  // z

          // 角速度：度/秒 -> 弧度/秒。
          gyr_final[0] = raw.hi91.gyr[0] * DEG_TO_RAD;
          gyr_final[1] = raw.hi91.gyr[1] * DEG_TO_RAD;
          gyr_final[2] = raw.hi91.gyr[2] * DEG_TO_RAD;

          // 加速度：g -> m/s²。
          acc_final[0] = raw.hi91.acc[0] * GRAVITY;
          acc_final[1] = raw.hi91.acc[1] * GRAVITY;
          acc_final[2] = raw.hi91.acc[2] * GRAVITY;

          // 欧拉角：度 -> 弧度。
          roll_new = raw.hi91.roll * DEG_TO_RAD;
          pitch_new = raw.hi91.pitch * DEG_TO_RAD;
          yaw_new = raw.hi91.yaw * DEG_TO_RAD;

          temp = static_cast<int16_t>(raw.hi91.temp);
          valid = true;
        } else if (raw.hi83.tag == 0x83) {
          // HI83 数据包：扩展数据包。
          uint32_t bm = raw.hi83.data_bitmap;
          if ((bm & HI83_BMAP_QUAT) && (bm & HI83_BMAP_GYR_B) &&
              (bm & HI83_BMAP_ACC_B) && (bm & HI83_BMAP_RPY)) {
            // HI83 四元数顺序 [w, x, y, z]，对齐存储；数据已是 SI 单位（弧度、m/s²）。
            quat_final[0] = static_cast<float>(raw.hi83.quat[0]);  // w
            quat_final[1] = static_cast<float>(raw.hi83.quat[1]);  // x
            quat_final[2] = static_cast<float>(raw.hi83.quat[2]);  // y
            quat_final[3] = static_cast<float>(raw.hi83.quat[3]);  // z

            gyr_final[0] = static_cast<float>(raw.hi83.gyr_b[0]);
            gyr_final[1] = static_cast<float>(raw.hi83.gyr_b[1]);
            gyr_final[2] = static_cast<float>(raw.hi83.gyr_b[2]);

            acc_final[0] = static_cast<float>(raw.hi83.acc_b[0]);
            acc_final[1] = static_cast<float>(raw.hi83.acc_b[1]);
            acc_final[2] = static_cast<float>(raw.hi83.acc_b[2]);

            roll_new = static_cast<float>(raw.hi83.rpy[0]);
            pitch_new = static_cast<float>(raw.hi83.rpy[1]);
            yaw_new = static_cast<float>(raw.hi83.rpy[2]);

            if (bm & HI83_BMAP_TEMPERATURE) {
              temp = static_cast<int16_t>(std::lround(raw.hi83.temperature));
            }
            valid = true;
          }
        }

        if (valid) {
          shared_->UpdateImuState(
              quat_final, gyr_final, acc_final,
              roll_new, pitch_new, yaw_new,
              temp
          );
#if 0
          std::stringstream state_stream;
          state_stream << "state: ";
          state_stream << std::right << std::fixed << std::setprecision(4);
          state_stream << " quaternion = [" << std::setw(8) << quat_final[0]
                       << ", " << std::setw(8) << quat_final[1]
                       << ", " << std::setw(8) << quat_final[2]
                       << ", " << std::setw(8) << quat_final[3] << "], "
                       << " rpy = [" << std::setw(8) << roll_new
                       << ", " << std::setw(8) << pitch_new
                       << ", " << std::setw(8) << yaw_new << "], "
                       << " gyroscope = [" << std::setw(8) <<gyr_final[0]
                       << ", " << std::setw(8) <<gyr_final[1]
                       << ", " << std::setw(8) <<gyr_final[2] << "], "
                       << " accelerometer = [" << std::setw(16) << acc_final[0]
                       << ", " << std::setw(16) << acc_final[1]
                       << ", " << std::setw(16) << acc_final[2] << "]";
          std::cout << state_stream.str() << std::endl;
#endif
        }
      } else if (rev < 0) {
        // 解析错误，重置状态。
        memset(&raw, 0, sizeof(raw));
      }
    }
  }
}

}  // namespace lyenbot_sdk
