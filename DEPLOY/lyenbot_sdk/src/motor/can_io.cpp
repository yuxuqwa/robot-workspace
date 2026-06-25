#include "lyenbot_sdk/motor/can_io.hpp"

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <thread>

#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <linux/sockios.h>

namespace lyenbot_sdk {
namespace can_io {

namespace {

bool RunCommand(const std::string &cmd, std::string *err) {
  int ret = std::system(cmd.c_str());
  if (ret != 0) {
    if (err) {
      *err = "command failed: " + cmd;
    }
    return false;
  }
  return true;
}

}  // namespace

bool SetupInterface(const CanBusConfig &cfg, std::string *err) {
  if (!cfg.enabled) {
    return true;
  }
  if (cfg.name.empty()) {
    if (err) {
      *err = "can interface name is empty";
    }
    return false;
  }

  // 如果 auto_setup 为 false，跳过所有 ip link 命令（调试时使用）
  if (!cfg.auto_setup) {
    // 跳过自动设置（静默模式，不输出日志）
    return true;
  }
  if (::geteuid() != 0) {
    // 非 root 无法执行 ip link，自动跳过，避免启动失败。
    std::cerr << "[lyenbot_sdk] WARNING: auto_setup requires root, skipping ip link setup for "
              << cfg.name << std::endl;
    return true;
  }

  std::string cmd;
  // 统一把接口拉到"可预期状态"，避免上次残留配置干扰。
  // 注意：需要 root 或 CAP_NET_ADMIN 权限。
  cmd = "ip link set " + cfg.name + " down";
  if (!RunCommand(cmd, err)) {
    return false;
  }

  cmd = "ip link set " + cfg.name +
        " type can bitrate " + std::to_string(cfg.bitrate) +
        " restart-ms " + std::to_string(cfg.restart_ms);
  if (!RunCommand(cmd, err)) {
    return false;
  }

  // 提高 tx 队列长度，降低高频控制下的丢帧概率。
  cmd = "ip link set " + cfg.name + " txqueuelen " + std::to_string(cfg.txqueuelen);
  if (!RunCommand(cmd, err)) {
    return false;
  }

  cmd = "ip link set " + cfg.name + " up";
  if (!RunCommand(cmd, err)) {
    return false;
  }

  // CAN 接口设置完成（静默模式，不输出日志）
  return true;
}

int OpenSocket(const std::string &ifname, std::string *err) {
  int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    if (err) {
      *err = std::string("socket error: ") + std::strerror(errno);
    }
    return -1;
  }

  // 解析接口索引并绑定到指定 CAN 口。
  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    if (err) {
      *err = std::string("ioctl error: ") + std::strerror(errno);
    }
    ::close(fd);
    return -1;
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    if (err) {
      *err = std::string("bind error: ") + std::strerror(errno);
    }
    ::close(fd);
    return -1;
  }

  // CAN 接口打开成功（静默模式，不输出日志）
  return fd;
}

bool SetSocketOptions(int fd, int sndbuf_bytes, int rcvbuf_bytes, std::string *err) {
  if (fd < 0) {
    if (err) {
      *err = "invalid fd";
    }
    return false;
  }
  if (sndbuf_bytes > 0) {
    // 发送缓冲区：可选调优，适合高频控制流量。
    if (setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf_bytes, sizeof(sndbuf_bytes)) != 0) {
      if (err) {
        *err = std::string("setsockopt SO_SNDBUF failed: ") + std::strerror(errno);
      }
      return false;
    }
  }
  if (rcvbuf_bytes > 0) {
    // 接收缓冲区：可选调优，适合反馈突发场景。
    if (setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf_bytes, sizeof(rcvbuf_bytes)) != 0) {
      if (err) {
        *err = std::string("setsockopt SO_RCVBUF failed: ") + std::strerror(errno);
      }
      return false;
    }
  }
  return true;
}

bool SendBatch(int fd, const std::vector<can_frame> &frames, std::string *err) {
  if (fd < 0) {
    if (err) {
      *err = "invalid fd";
    }
    return false;
  }
  
  if (frames.empty()) {
    return true;
  }
  
  // 按电机 CAN ID 分组，每个电机可能有多个帧
  // 使用 map 来存储每个电机的帧列表
  std::map<uint16_t, std::vector<can_frame>> frames_by_motor;
  for (const auto &frame : frames) {
    uint16_t can_id = frame.can_id & 0x7FF;  // 提取 CAN ID（11位）
    frames_by_motor[can_id].push_back(frame);
  }
  
  // 如果只有一个电机，需要在每帧之间等待1ms
  bool single_motor = (frames_by_motor.size() == 1);
  
  // 计算最大帧数（所有电机中帧数最多的）
  size_t max_frames = 0;
  for (const auto &pair : frames_by_motor) {
    max_frames = std::max(max_frames, pair.second.size());
  }
  
  // 按轮询方式发送：先发送所有电机的第一帧，再发送所有电机的第二帧...
  // 这样可以避免同一电机的多帧命令连续发送，给电机足够的响应时间
  for (size_t frame_idx = 0; frame_idx < max_frames; ++frame_idx) {
    for (const auto &pair : frames_by_motor) {
      const auto &motor_frames = pair.second;
      
      // 如果这个电机有第 frame_idx 帧，则发送
      if (frame_idx < motor_frames.size()) {
        const auto &frame = motor_frames[frame_idx];
        
        // 发送帧
    ssize_t n = ::write(fd, &frame, sizeof(frame));
    if (n != static_cast<ssize_t>(sizeof(frame))) {
      if (err) {
        *err = std::string("can write failed: ") + std::strerror(errno);
      }
      return false;
    }
        
        // CAN 帧发送成功（静默模式，不输出日志）
        
        // 如果只有一个电机，在每帧发送后等待1ms（最后一帧除外）
        // 这样可以给电机足够的响应时间
        if (single_motor && frame_idx < max_frames - 1) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    }
  }
  
  return true;
}

bool SendOrdered(int fd, const std::vector<can_frame> &frames, std::string *err) {
  if (fd < 0) {
    if (err) {
      *err = "invalid fd";
    }
    return false;
  }
  if (frames.empty()) {
    return true;
  }
  for (const auto &frame : frames) {
    ssize_t n = ::write(fd, &frame, sizeof(frame));
    if (n != static_cast<ssize_t>(sizeof(frame))) {
      if (err) {
        *err = std::string("can write failed: ") + std::strerror(errno);
      }
      return false;
    }
  }
  return true;
}

bool ReadFrame(int fd, can_frame *out, std::string *err) {
  if (fd < 0 || !out) {
    if (err) {
      *err = "invalid fd or output";
    }
    return false;
  }

  // 使用超时 poll，避免退出时永久阻塞在 read。
  struct pollfd pfd;
  pfd.fd = fd;
  pfd.events = POLLIN;
  pfd.revents = 0;

  int ret = ::poll(&pfd, 1, 100);
  if (ret == 0) {
    return false;
  }
  if (ret < 0) {
    if (errno == EINTR) {
      return false;
    }
    if (err) {
      *err = std::string("poll error: ") + std::strerror(errno);
    }
    return false;
  }

  ssize_t n = ::read(fd, out, sizeof(*out));
  if (n != static_cast<ssize_t>(sizeof(*out))) {
    if (err) {
      *err = std::string("read error: ") + std::strerror(errno);
    }
    return false;
  }
  return true;
}

bool GetOutQueueBytes(int fd, int *out_bytes, std::string *err) {
  if (fd < 0 || !out_bytes) {
    if (err) {
      *err = "invalid fd or output";
    }
    return false;
  }
  int outq = 0;
  if (ioctl(fd, SIOCOUTQ, &outq) != 0) {
    if (err) {
      *err = std::string("ioctl SIOCOUTQ failed: ") + std::strerror(errno);
    }
    return false;
  }
  *out_bytes = outq;
  return true;
}

}  // namespace can_io
}  // namespace lyenbot_sdk
