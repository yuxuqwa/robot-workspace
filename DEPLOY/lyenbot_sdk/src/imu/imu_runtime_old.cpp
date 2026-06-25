#include "lyenbot_sdk/imu/imu_runtime.hpp"

#include <poll.h>
#include <cstring>
#include <iostream>
#include <cmath>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>

#include "lyenbot_sdk/imu/imu_io.hpp"
#include "lyenbot_sdk/types.hpp"

extern "C" {
#include "lyenbot_sdk/imu/hipnuc/hipnuc_dec.h"
}

namespace lyenbot_sdk {

namespace {
constexpr float DEG_TO_RAD = 0.0174532925199433f;
constexpr float GRAVITY = 9.8f;
constexpr double M_PI_D = 3.14159265358979323846;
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

  // 定义修正四元数：绕 Z 轴顺时针旋转 90 度（-90 度），实现 X-Roll, Y-Pitch 的轴向重映射。
  tf2::Quaternion q_fix;
  q_fix.setRPY(0.0, 0.0, -M_PI_D / 2.0);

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
        // 解析原始数据。
        tf2::Quaternion q_raw;
        tf2::Vector3 acc_raw, gyr_raw;
        float rpy_raw[3] = {0.0f, 0.0f, 0.0f};
        int16_t temp = 0;
        bool valid = false;

        if (raw.hi91.tag == 0x91) {
          // HI91 数据包：浮点型 IMU 数据。
          // 注意：HIPNUC 四元数顺序为 [w, x, y, z]，tf2::Quaternion 构造函数为 (x, y, z, w)。
          q_raw = tf2::Quaternion(
              raw.hi91.quat[1],  // x
              raw.hi91.quat[2],  // y
              raw.hi91.quat[3],  // z
              raw.hi91.quat[0]   // w
          );

          // 角速度：度/秒 -> 弧度/秒。
          gyr_raw = tf2::Vector3(
              raw.hi91.gyr[0] * DEG_TO_RAD,
              raw.hi91.gyr[1] * DEG_TO_RAD,
              raw.hi91.gyr[2] * DEG_TO_RAD
          );

          // 加速度：g -> m/s²。
          acc_raw = tf2::Vector3(
              raw.hi91.acc[0] * GRAVITY,
              raw.hi91.acc[1] * GRAVITY,
              raw.hi91.acc[2] * GRAVITY
          );

          // 欧拉角：度 -> 弧度。
          rpy_raw[0] = raw.hi91.roll * DEG_TO_RAD;
          rpy_raw[1] = raw.hi91.pitch * DEG_TO_RAD;
          rpy_raw[2] = raw.hi91.yaw * DEG_TO_RAD;

          temp = static_cast<int16_t>(raw.hi91.temp);
          valid = true;
        } else if (raw.hi83.tag == 0x83) {
          // HI83 数据包：扩展数据包。
          uint32_t bm = raw.hi83.data_bitmap;
          if ((bm & HI83_BMAP_QUAT) && (bm & HI83_BMAP_GYR_B) &&
              (bm & HI83_BMAP_ACC_B) && (bm & HI83_BMAP_RPY)) {
            // HI83 数据已经是 SI 单位（弧度、m/s²）。
            q_raw = tf2::Quaternion(
                raw.hi83.quat[1],  // x
                raw.hi83.quat[2],  // y
                raw.hi83.quat[3],  // z
                raw.hi83.quat[0]   // w
            );

            gyr_raw = tf2::Vector3(
                raw.hi83.gyr_b[0],
                raw.hi83.gyr_b[1],
                raw.hi83.gyr_b[2]
            );

            acc_raw = tf2::Vector3(
                raw.hi83.acc_b[0],
                raw.hi83.acc_b[1],
                raw.hi83.acc_b[2]
            );

            rpy_raw[0] = raw.hi83.rpy[0];
            rpy_raw[1] = raw.hi83.rpy[1];
            rpy_raw[2] = raw.hi83.rpy[2];

            if (bm & HI83_BMAP_TEMPERATURE) {
              temp = static_cast<int16_t>(std::lround(raw.hi83.temperature));
            }
            valid = true;
          }
        }

        if (valid) {
          // 坐标映射：应用绕 Z 轴顺时针旋转 90° 的变换。
          // 新姿态 = 修正旋转 * 原始姿态（四元数乘法）。
          tf2::Quaternion q_new = q_fix * q_raw;
          q_new.normalize();

          float qx = q_new.x();
          float qy = q_new.y();

          q_new.setX(- qy);
          q_new.setY(qx);

          // 使用旋转矩阵同步修正加速度和角速度向量，保证坐标系一致性。
          tf2::Matrix3x3 rot_mat(q_fix);
          tf2::Vector3 acc_new = rot_mat * acc_raw;
          tf2::Vector3 gyr_new = rot_mat * gyr_raw;

          // 从修正后的四元数计算新的欧拉角。
          double roll_new, pitch_new, yaw_new;
          tf2::Matrix3x3(q_new).getRPY(roll_new, pitch_new, yaw_new);

          // 转换为 float 数组并更新 SharedData（线程安全）。
          float quat_final[4] = {
              static_cast<float>(q_new.w()),
              static_cast<float>(q_new.x()),
              static_cast<float>(q_new.y()),
              static_cast<float>(q_new.z())
          };

          float gyr_final[3] = {
            - static_cast<float>(gyr_new.y()),
              static_cast<float>(gyr_new.x()),
              static_cast<float>(gyr_new.z())
          };

          float acc_final[3] = {
            - static_cast<float>(acc_new.y()),
              static_cast<float>(acc_new.x()),
              static_cast<float>(acc_new.z())
          };

          shared_->UpdateImuState(
              quat_final, gyr_final, acc_final,
              static_cast<float>(roll_new),
              static_cast<float>(pitch_new),
              static_cast<float>(yaw_new),
              temp
          );
        }
      } else if (rev < 0) {
        // 解析错误，重置状态。
        memset(&raw, 0, sizeof(raw));
      }
    }
  }
}

}  // namespace lyenbot_sdk
