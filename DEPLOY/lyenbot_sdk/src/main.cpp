#include <atomic>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

#include "lyenbot_sdk/config.hpp"
#include "lyenbot_sdk/motor/motor_runtime.hpp"
#include "lyenbot_sdk/imu/imu_runtime.hpp"

namespace {

std::atomic<bool> g_stop{false};

void SetCan(){
  system("echo \"123\"|sudo -S ip link set can0 down");
  system("echo \"123\"|sudo -S ip link set can1 down");
  system("echo \"123\"|sudo -S ip link set can2 down");
  system("echo \"123\"|sudo -S ip link set can3 down");
  system("echo \"123\"|sudo -S ip link set can0 txqueuelen 2000");
  system("echo \"123\"|sudo -S ip link set can1 txqueuelen 2000");
  system("echo \"123\"|sudo -S ip link set can2 txqueuelen 2000");
  system("echo \"123\"|sudo -S ip link set can3 txqueuelen 2000");
  system("echo \"123\"|sudo -S ip link set can0 type can bitrate 1000000");
  system("echo \"123\"|sudo -S ip link set can1 type can bitrate 1000000");
  system("echo \"123\"|sudo -S ip link set can2 type can bitrate 1000000");
  system("echo \"123\"|sudo -S ip link set can3 type can bitrate 1000000");
  system("echo \"123\"|sudo -S ip link set can0 up");
  system("echo \"123\"|sudo -S ip link set can1 up");
  system("echo \"123\"|sudo -S ip link set can2 up");
  system("echo \"123\"|sudo -S ip link set can3 up");

}
void HandleSignal(int) {
  SetCan();//重置can端口，清除缓存
  system("killall -9 lyenbot_sdk_server_support_unitree_sdk");// 杀死所有线程
  g_stop.store(true);
}

void PrintUsage(const char *prog) {
  std::cout << "Usage: " << prog << " --config <path>" << std::endl;
}

}  // namespace

int main(int argc, char **argv) {
  // 支持通过命令行覆盖默认配置路径。
  std::string config_path = "config/lyenbot_sdk.yaml";
  SetCan();
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      PrintUsage(argv[0]);
      return 0;
    }
  }

  lyenbot_sdk::SdkConfig cfg;
  std::string err;
  // 解析 YAML 配置，失败直接退出并打印原因。
  if (!lyenbot_sdk::LoadConfig(config_path, &cfg, &err)) {
    std::cerr << "[lyenbot_sdk] config error: " << err << std::endl;
    return 1;
  }

  lyenbot_sdk::MotorRuntime runtime;
  // 初始化运行时：建立映射、初始化 CAN、初始化 DDS。
  if (!runtime.Init(cfg, &err)) {
    std::cerr << "[lyenbot_sdk] init error: " << err << std::endl;
    return 1;
  }

  // 初始化 IMU 运行时，共享 MotorRuntime 的 SharedData。
  lyenbot_sdk::ImuRuntime imu_runtime;
  if (!imu_runtime.Init(cfg.imu, runtime.GetSharedData(), &err)) {
    std::cerr << "[lyenbot_sdk] IMU init error: " << err << std::endl;
    return 1;
  }

  // 捕获退出信号，触发安全停止。
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);

  runtime.Start();
  imu_runtime.Start();
  // 服务器已启动（静默模式，不输出日志）

  // 主线程空转等待 stop 标志，避免退出后子线程悬挂。
  while (!g_stop.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  
  imu_runtime.Stop();
  runtime.Stop();
  // 服务器已停止（静默模式，不输出日志）
  
  return 0;
}
