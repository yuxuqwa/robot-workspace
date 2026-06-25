#ifndef LYENBOT_SDK_IMU_IO_HPP
#define LYENBOT_SDK_IMU_IO_HPP

#include <string>

namespace lyenbot_sdk {
namespace imu_io {

// 打开并配置串口。
int OpenSerialPort(const std::string &port, int baud_rate, std::string *err);

// 关闭串口。
void CloseSerialPort(int fd);

// 读取串口数据（非阻塞）。
int ReadSerialData(int fd, uint8_t *buf, size_t buf_size, std::string *err);

}  // namespace imu_io
}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_IMU_IO_HPP
