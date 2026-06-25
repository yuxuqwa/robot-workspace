#include "lyenbot_sdk/imu/imu_runtime.hpp"

#include <poll.h>
#include <cstring>
#include <iostream>
#include <cmath>
#include <cfloat>
#include <iomanip>
#include <sstream>

#include "lyenbot_sdk/imu/imu_io.hpp"
#include "lyenbot_sdk/types.hpp"

extern "C" {
#include "lyenbot_sdk/imu/hipnuc/hipnuc_dec.h"
}

namespace lyenbot_sdk {

// ========== IIR 巴特沃斯低通滤波器配置（可实时修改） ==========
// 阶数 1–4，在代码初始位置设置；可通过 SetFilterOrder/
static int g_imu_filter_order = 2;
static float g_imu_filter_fc = 20.0f;
static float g_imu_filter_fs = 200.0f;

void ImuRuntime::SetFilterOrder(int order) {
  if (order >= 1 && order <= 4) g_imu_filter_order = order;
}
void ImuRuntime::SetFilterParams(float fc, float fs) {
  if (fc > 0.1f && fc < 2000.0f) g_imu_filter_fc = fc;
  if (fs > 10.0f && fs < 2000.0f) g_imu_filter_fs = fs;
}

// 输入输出校验：异常值限制
static constexpr float GYR_MAX = 69.813170f;   // 角速度 rad/s（最大量程4000°/s 换算，4000 × π/180 ≈ 69.813170）
static constexpr float ACC_MAX = 313.812800f;  // 加速度 m/s²（最大量程32G 换算，32 × 9.80665 ≈ 313.812800）
static constexpr float RPY_MAX = 3.141593f;    // 欧拉角 rad（最大范围±180° 换算，180 × π/180 ≈ 3.141593，俯仰角±90°≤3.141593，统一取最大值）
namespace {
constexpr float DEG_TO_RAD = 0.0174532925199433f;
constexpr float GRAVITY = 9.8f;

// 校验并钳位：NaN/inf 用 fallback，超限则钳位
inline float ValidateAndClamp(float v, float fallback, float limit) {
  if (!std::isfinite(v)) return fallback;
  if (v > limit) return limit;
  if (v < -limit) return -limit;
  return v;
}

// 1 阶 IIR 低通（巴特沃斯型）
inline float Filter1Pole(float x, float& y1, float fc, float fs) {
  float omega = 2.0f * 3.14159265f * fc / fs;
  float alpha = std::tan(omega / 2.0f) / (1.0f + std::tan(omega / 2.0f));
  float y = alpha * x + (1.0f - alpha) * y1;
  y1 = y;
  return y;
}

// 2 阶巴特沃斯 biquad 系数（Q=1/√2）
struct BiquadCoeff {
  float b0, b1, b2, a0, a1, a2;
};
inline BiquadCoeff BiquadButterworth2(float fc, float fs) {
  float omega = 2.0f * 3.14159265f * fc / fs;
  float cosw = std::cos(omega);
  float sinw = std::sin(omega);
  float Q = 0.70710678f;  // 1/√2
  float alpha = sinw / (2.0f * Q);
  BiquadCoeff c;
  c.b0 = (1.0f - cosw) / 2.0f;
  c.b1 = 1.0f - cosw;
  c.b2 = c.b0;
  c.a0 = 1.0f + alpha;
  c.a1 = -2.0f * cosw;
  c.a2 = 1.0f - alpha;
  return c;
}

// 4 阶巴特沃斯第二级 Q 值
inline BiquadCoeff BiquadButterworth4Section1(float fc, float fs) {
  float omega = 2.0f * 3.14159265f * fc / fs;
  float cosw = std::cos(omega);
  float sinw = std::sin(omega);
  float Q = 0.54119610f;  // 1/(2*sin(π/8))
  float alpha = sinw / (2.0f * Q);
  BiquadCoeff c;
  c.b0 = (1.0f - cosw) / 2.0f;
  c.b1 = 1.0f - cosw;
  c.b2 = c.b0;
  c.a0 = 1.0f + alpha;
  c.a1 = -2.0f * cosw;
  c.a2 = 1.0f - alpha;
  return c;
}
inline BiquadCoeff BiquadButterworth4Section2(float fc, float fs) {
  float omega = 2.0f * 3.14159265f * fc / fs;
  float cosw = std::cos(omega);
  float sinw = std::sin(omega);
  float Q = 1.30656296f;  // 1/(2*sin(3π/8))
  float alpha = sinw / (2.0f * Q);
  BiquadCoeff c;
  c.b0 = (1.0f - cosw) / 2.0f;
  c.b1 = 1.0f - cosw;
  c.b2 = c.b0;
  c.a0 = 1.0f + alpha;
  c.a1 = -2.0f * cosw;
  c.a2 = 1.0f - alpha;
  return c;
}

// 单级 biquad 滤波
inline float BiquadStep(float x, float& x1, float& x2, float& y1, float& y2,
                        const BiquadCoeff& c) {
  float y = (c.b0 * x + c.b1 * x1 + c.b2 * x2 - c.a1 * y1 - c.a2 * y2) / c.a0;
  x2 = x1;
  x1 = x;
  y2 = y1;
  y1 = y;
  return y;
}

// 对单通道应用 IIR 滤波（阶数 1–4）
float ApplyImuFilter(float x, int ch, int order, float fc, float fs,
                     float* y1, float* y1p, float* x1, float* x2, float* y2,
                     float* x1b, float* x2b, float* y1b, float* y2b) {
  if (order <= 0 || order > 4) return x;
  float fc_safe = (fc > 0.1f && fc < fs * 0.49f) ? fc : 20.0f;
  float fs_safe = (fs > 10.0f) ? fs : 200.0f;

  if (order == 1) {
    return Filter1Pole(x, y1[ch], fc_safe, fs_safe);
  }
  if (order == 2) {
    auto c = BiquadButterworth2(fc_safe, fs_safe);
    return BiquadStep(x, x1[ch], x2[ch], y1[ch], y2[ch], c);
  }
  if (order == 3) {
    float t = Filter1Pole(x, y1p[ch], fc_safe, fs_safe);
    auto c = BiquadButterworth2(fc_safe, fs_safe);
    return BiquadStep(t, x1[ch], x2[ch], y1[ch], y2[ch], c);
  }
  // order == 4
  auto c1 = BiquadButterworth4Section1(fc_safe, fs_safe);
  float t = BiquadStep(x, x1[ch], x2[ch], y1[ch], y2[ch], c1);
  auto c2 = BiquadButterworth4Section2(fc_safe, fs_safe);
  return BiquadStep(t, x1b[ch], x2b[ch], y1b[ch], y2b[ch], c2);
}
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
          // 输入校验 + IIR 滤波 + 输出校验
          int ord = (g_imu_filter_order >= 1 && g_imu_filter_order <= 4)
                    ? g_imu_filter_order : 2;
          float fc = g_imu_filter_fc;
          float fs = g_imu_filter_fs;

          for (int k = 0; k < 3; ++k) {
            float in = gyr_final[k];
            float fb = filter_y1_[k];
            in = ValidateAndClamp(in, fb, GYR_MAX);
            gyr_final[k] = ApplyImuFilter(in, k, ord, fc, fs,
                filter_y1_, filter_1p_, filter_x1_, filter_x2_, filter_y2_,
                filter_x1b_, filter_x2b_, filter_y1b_, filter_y2b_);
            gyr_final[k] = ValidateAndClamp(gyr_final[k], fb, GYR_MAX);
          }
          for (int k = 0; k < 3; ++k) {
            float in = acc_final[k];
            float fb = filter_y1_[3 + k];
            in = ValidateAndClamp(in, fb, ACC_MAX);
            acc_final[k] = ApplyImuFilter(in, 3 + k, ord, fc, fs,
                filter_y1_, filter_1p_, filter_x1_, filter_x2_, filter_y2_,
                filter_x1b_, filter_x2b_, filter_y1b_, filter_y2b_);
            acc_final[k] = ValidateAndClamp(acc_final[k], fb, ACC_MAX);
          }
          float rpy_in[3] = {roll_new, pitch_new, yaw_new};
          float rpy_out[3];
          for (int k = 0; k < 3; ++k) {
            float in = rpy_in[k];
            float fb = filter_y1_[6 + k];
            in = ValidateAndClamp(in, fb, RPY_MAX);
            rpy_out[k] = ApplyImuFilter(in, 6 + k, ord, fc, fs,
                filter_y1_, filter_1p_, filter_x1_, filter_x2_, filter_y2_,
                filter_x1b_, filter_x2b_, filter_y1b_, filter_y2b_);
            rpy_out[k] = ValidateAndClamp(rpy_out[k], fb, RPY_MAX);
          }
          roll_new = rpy_out[0];
          pitch_new = rpy_out[1];
          yaw_new = rpy_out[2];

          shared_->UpdateImuState(
              quat_final, gyr_final, acc_final,
              roll_new, pitch_new, yaw_new,
              temp
          );
#if 1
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
