#include "lyenbot_sdk/imu/imu_io.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <cstring>
#include <cerrno>

namespace lyenbot_sdk {
namespace imu_io {

int OpenSerialPort(const std::string &port, int baud_rate, std::string *err) {
  int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    if (err) {
      *err = "failed to open " + port + ": " + strerror(errno);
    }
    return -1;
  }
  
  // Use standard termios (works for standard baud rates including 921600)
  struct termios tty;
  if (tcgetattr(fd, &tty) != 0) {
    if (err) {
      *err = "failed to get termios: " + std::string(strerror(errno));
    }
    close(fd);
    return -1;
  }
  
  // Set baud rate
  speed_t speed = B9600;
  switch (baud_rate) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    case 230400: speed = B230400; break;
    case 460800: speed = B460800; break;
    case 921600: speed = B921600; break;
    default:
      if (err) {
        *err = "unsupported baud rate: " + std::to_string(baud_rate);
      }
      close(fd);
      return -1;
  }
  
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_lflag = 0;
  tty.c_iflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VTIME] = 10;
  tty.c_cc[VMIN] = 0;
  
  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    if (err) {
      *err = "failed to set termios: " + std::string(strerror(errno));
    }
    close(fd);
    return -1;
  }
  
  return fd;
}

void CloseSerialPort(int fd) {
  if (fd >= 0) {
    close(fd);
  }
}

int ReadSerialData(int fd, uint8_t *buf, size_t buf_size, std::string *err) {
  if (fd < 0 || !buf || buf_size == 0) {
    if (err) {
      *err = "invalid parameters";
    }
    return -1;
  }
  
  ssize_t n = read(fd, buf, buf_size);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0;  // 没有数据可读，不是错误。
    }
    if (err) {
      *err = "read error: " + std::string(strerror(errno));
    }
    return -1;
  }
  
  return static_cast<int>(n);
}

}  // namespace imu_io
}  // namespace lyenbot_sdk
