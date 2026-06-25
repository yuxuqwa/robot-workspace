/**
 * @file dds_monitor.cpp
 * @brief DDS 监控工具：订阅 lyenbot_sdk 发布的 LowState / LowCmd 话题，
 *        按可配置频率打印消息内容，支持统计、详细/紧凑输出及按 slot 显示电机数据。
 *       
 */

#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <atomic>
#include <fstream>
#include <filesystem>
#include <ctime>
#include <cstdio>
#include <vector>
#include <mutex>

#include "lyenbot_sdk/dds_types.hpp"

#if 1
#include <dds/dds.hpp>
#endif

namespace {

/// 全局运行标志，收到 SIGINT/SIGTERM 时置为 false
volatile bool g_running = true;

/// 信号处理：Ctrl+C 等时优雅退出
void SignalHandler(int) {
  g_running = false;
}

/// 打印命令行用法说明
void PrintUsage(const char* prog) {
  std::cout << "Usage: " << prog << " [OPTIONS]\n"
            << "Options:\n"
            << "  --domain DOMAIN      DDS Domain ID (default: 0)\n"
            << "  --state-topic TOPIC  LowState topic name (default: rt/low_state)\n"
            << "  --cmd-topic TOPIC    LowCmd topic name (default: rt/low_cmd)\n"
            << "  --imu-topic TOPIC    IMUState topic name (reserved, default: rt/imu_state)\n"
            << "  --rate RATE          Console print / snapshot rate in Hz (default: 200)\n"
            << "  --save-csv           Save printed LowState/LowCmd data to CSV\n"
            << "  --csv-dir DIR        Directory to place CSV files (default: .)\n"
            << "  --joystick-log FILE  Append wireless_remote[40] (gamepad) to FILE each print tick\n"
            << "  --lowstate           Show LowState detailed only\n"
            << "  --lowcmd             Show LowCmd only\n"
            << "  --state-only         Same as --lowstate only (no LowCmd)\n"
            << "  -h, --help           Show this help\n"
            << "  If none of --lowstate/--lowcmd/--state-only: show LowState + LowCmd.\n"
            << "\n"
            << "Examples:\n"
            << "  " << prog << " --lowstate\n"
            << "  " << prog << " --lowcmd --rate 10\n"
            << "  " << prog << " --lowstate --save-csv --csv-dir ./logs\n"
            << "  " << prog << " --lowstate --joystick-log ./joystick.log\n";
}

/**
 * 解析 --slots 参数：支持 "0,1,2" 或 "0-5" 或 "all"。
 * 返回要显示的电机 slot 集合；空集合表示使用默认（前 4 个 slot）。
 */
std::set<int> ParseSlots(const std::string& slot_str) {
  std::set<int> slots;
  if (slot_str.empty() || slot_str == "all") {
    return slots;  // 空或 "all" 时由调用方决定（默认显示前 4 个）
  }

  size_t pos = 0;
  while (pos < slot_str.length()) {
    size_t comma_pos = slot_str.find(',', pos);
    std::string part = slot_str.substr(pos, comma_pos - pos);

    size_t dash_pos = part.find('-');
    if (dash_pos != std::string::npos) {
      // 区间格式：如 0-5
      int start = std::stoi(part.substr(0, dash_pos));
      int end = std::stoi(part.substr(dash_pos + 1));
      for (int i = start; i <= end; ++i) {
        slots.insert(i);
      }
    } else {
      // 单个数字
      slots.insert(std::stoi(part));
    }

    if (comma_pos == std::string::npos) {
      break;
    }
    pos = comma_pos + 1;
  }
  return slots;
}

/// 单话题：自首次收到样本以来的累计条数与平均接收频率 (Hz)
struct RxStats {
  mutable std::mutex mu_;
  uint64_t count_{0};
  std::chrono::steady_clock::time_point first_{};
  bool has_first_{false};

  void OnRx() {
    std::lock_guard<std::mutex> lock(mu_);
    const auto now = std::chrono::steady_clock::now();
    if (!has_first_) {
      first_ = now;
      has_first_ = true;
    }
    ++count_;
  }

  uint64_t Count() const {
    std::lock_guard<std::mutex> lock(mu_);
    return count_;
  }

  /// 自首次收到以来的平均接收频率 = count / (now - first)
  double AvgHzSinceFirst() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (!has_first_ || count_ == 0) return 0.0;
    const auto now = std::chrono::steady_clock::now();
    const double sec = std::chrono::duration<double>(now - first_).count();
    if (sec <= 0.0) return 0.0;
    return static_cast<double>(count_) / sec;
  }
};

/**
 * 详细打印 LowState：版本、模式、tick、IMU、35 路电机状态、无线遥控、reserve 等。
 * @param show_all_slots 为 true 时打印全部 35 个 slot，否则只打印有数据的 slot。
 */
void PrintLowStateDetailed(const lyenbot_sdk::dds_types::LowState& msg, bool show_all_slots = false) {
  std::cout << "  LowState Message:\n";
  // std::cout << "    version: [" << msg.version()[0] << ", " << msg.version()[1] << "]\n";
  // std::cout << "    mode_pr: " << static_cast<int>(msg.mode_pr()) << "\n";
  // std::cout << "    mode_machine: " << static_cast<int>(msg.mode_machine()) << "\n";
  std::cout << "    tick: " << msg.tick() << "\n";
  // std::cout << "    crc: 0x" << std::hex << msg.crc() << std::dec << "\n";

  // IMU 状态（四元数、RPY、角速度、加速度、温度）
  const auto& imu = msg.imu_state();
  std::cout << "    IMU State:\n";
  // std::cout << "      quaternion: [" << std::fixed << std::setprecision(4)
  //           << imu.quaternion()[0] << ", " << imu.quaternion()[1] << ", "
  //           << imu.quaternion()[2] << ", " << imu.quaternion()[3] << "]\n";
  std::cout << "      rpy: [" << std::setprecision(4)
            << imu.rpy()[0] << ", " << imu.rpy()[1] << ", " << imu.rpy()[2] << "] (rad)\n";
  std::cout << "      gyroscope: [" << std::setprecision(4)
            << imu.gyroscope()[0] << ", " << imu.gyroscope()[1] << ", "
            << imu.gyroscope()[2] << "] (rad/s)\n";
  std::cout << "      accelerometer: [" << std::setprecision(4)
            << imu.accelerometer()[0] << ", " << imu.accelerometer()[1] << ", "
            << imu.accelerometer()[2] << "] (m/s²)\n";
  std::cout << "      temperature: " << imu.temperature() << " (°C)\n";
  float lx,ly;
  memcpy(&lx, &msg.wireless_remote()[4], 4);
  memcpy(&ly, &msg.wireless_remote()[20], 4);
  // 手柄 / 无线遥控原始数据（Unitree 风格：wireless_remote[40]）
  std::cout << "    Joystick (wireless_remote[40]):\n";
  {
    std::cout << "  lx: " << lx << " ly: " << ly << std::endl;
  }

  // 35 路电机状态：mode, q, dq, ddq, tau_est, 温度, 电压, 传感器, motorstate 等
  std::cout << "    Motor States (13 slots):\n";
  for (int i = 0; i < 13; ++i) {
    const auto& ms = msg.motor_state()[i];
    bool has_data = (ms.q() != 0.0f || ms.dq() != 0.0f || ms.tau_est() != 0.0f || 
                     ms.vol() != 0.0f || ms.mode() != 0);
    if (has_data || show_all_slots) {
      std::cout << "      [" << std::setw(2) << std::setfill('0') << i << "] "
                // << "mode=" << static_cast<int>(ms.mode())
                << " q=" << std::setprecision(4) << ms.q()<<" (rad)"
                << " dq=" << ms.dq()<<" (rad/s)"
                //<< " ddq=" << ms.ddq()//角加速度
                << " tau_est=" << std::setprecision(3) << ms.tau_est()<<" (N*m)"//输出力矩
                // << " vol=" << std::setprecision(2) << ms.vol()//电压
                 << " temperature=[" << float(ms.temperature()[0])/100.0f << "," << float(ms.temperature()[1])/100.0f << "] (°C)"//温度
                //<< " sensor=[" << float(ms.sensor()[0]) << "," << float(ms.sensor()[1]) << "]"//编码器的值
                // << " motorstate=0x" << std::hex << ms.motorstate() << std::dec
                << "\n";
    }
  }
}

/**
 * 详细打印 LowCmd：模式、35 路电机命令（mode, q, dq, tau, kp, kd）、reserve。
 * @param show_all_slots 为 true 时打印全部 35 个 slot。
 */
void PrintLowCmdDetailed(const lyenbot_sdk::dds_types::LowCmd& msg, bool show_all_slots = false) {
  std::cout << "  LowCmd Message:\n";
  // 35 路电机命令
  std::cout << "    Motor Commands (13 slots):\n";
  for (int i = 0; i < 13; ++i) {
    const auto& mc = msg.motor_cmd()[i];
    bool has_data = (mc.mode() != 0 || mc.q() != 0.0f || mc.dq() != 0.0f || 
                     mc.tau() != 0.0f || mc.kp() != 0.0f || mc.kd() != 0.0f);
    if (has_data || show_all_slots) {
      std::cout << "      [" << std::setw(2) << std::setfill('0') << i << "] "
                //<< "mode=" << static_cast<int>(mc.mode())
                << " q=" << std::setprecision(4) << mc.q()<<" rad"
                << " dq=" << mc.dq()<<" rad/s"
                //<< " tau=" << std::setprecision(3) << mc.tau()<<" N*m"
                << " kp=" << mc.kp()
                << " kd=" << mc.kd()
                << "\n";
    }
  }
}

/// 详细打印独立 IMUState 话题的一条消息
void PrintIMUStateDetailed(const lyenbot_sdk::dds_types::IMUState& msg) {
  std::cout << "  IMUState Message:\n";
  std::cout << "    quaternion: [" << std::fixed << std::setprecision(4)
            << msg.quaternion()[0] << ", " << msg.quaternion()[1] << ", "
            << msg.quaternion()[2] << ", " << msg.quaternion()[3] << "]\n";
  std::cout << "    rpy: [" << std::setprecision(4)
            << msg.rpy()[0] << ", " << msg.rpy()[1] << ", " << msg.rpy()[2] << "] rad\n";
  std::cout << "    gyroscope: [" << std::setprecision(4)
            << msg.gyroscope()[0] << ", " << msg.gyroscope()[1] << ", "
            << msg.gyroscope()[2] << "] rad/s\n";
  std::cout << "    accelerometer: [" << std::setprecision(4)
            << msg.accelerometer()[0] << ", " << msg.accelerometer()[1] << ", "
            << msg.accelerometer()[2] << "] m/s²\n";
  std::cout << "    temperature: " << msg.temperature() << " °C\n";
}

}  // namespace

int main(int argc, char* argv[]) {
  // ---------- 默认参数 ----------
  int domain_id = 0;
  std::string state_topic = "rt/lowstate";
  std::string cmd_topic = "rt/lowcmd";
  std::string imu_topic = "rt/imu_state";
  float print_rate = 200.0f;
  // 显示/打印频率（--rate）；采集线程为 while+take，无固定 Hz（见启动 [INFO]）
  // 显示哪些话题：--lowstate / --lowcmd / --imu；未指定任一则三个都显示
  bool show_lowstate = false;
  bool show_lowcmd = true;
  bool use_explicit_display = false;
  bool save_csv = false;
  std::string csv_dir = ".";
  bool joystick_log_enabled = false;
  std::string joystick_log_path;

  // ---------- 解析命令行 ----------
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      PrintUsage(argv[0]);
      return 0;
    } else if (arg == "--domain" && i + 1 < argc) {
      domain_id = std::stoi(argv[++i]);
    } else if (arg == "--state-topic" && i + 1 < argc) {
      state_topic = argv[++i];
    } else if (arg == "--cmd-topic" && i + 1 < argc) {
      cmd_topic = argv[++i];
    } else if (arg == "--imu-topic" && i + 1 < argc) {
      imu_topic = argv[++i];
    } else if (arg == "--rate" && i + 1 < argc) {
      print_rate = std::stof(argv[++i]);
    } else if (arg == "--save-csv") {
      save_csv = true;
    } else if (arg == "--csv-dir" && i + 1 < argc) {
      csv_dir = argv[++i];
    } else if (arg == "--joystick-log" && i + 1 < argc) {
      joystick_log_enabled = true;
      joystick_log_path = argv[++i];
    } else if (arg == "--lowstate") {
      show_lowstate = true;
      use_explicit_display = true;
    } else if (arg == "--lowcmd") {
      show_lowcmd = true;
      use_explicit_display = true;
    } else if (arg == "--state-only") {
      show_lowstate = true;
      show_lowcmd = false;
      use_explicit_display = true;
    }
  }

  // 未指定任何显示选项时，默认显示 LowState + LowCmd
  if (!use_explicit_display) {
    show_lowstate = true;
    show_lowcmd = true;   
  }

  std::cout << "[INFO] DDS Monitor - Domain " << domain_id << std::endl;
  std::cout << "[INFO] Topics: " << state_topic << ", " << cmd_topic << ", " << imu_topic << std::endl;
  std::cout << "[INFO] 控制台/快照打印频率: " << print_rate << " Hz（--rate）" << std::endl;
  std::cout << "[INFO] 采集线程：无样本时 sleep 100µs；有样本时连续 take。[STATS] 为自首次收到以来的累计条数与平均 Hz" << std::endl;

#if 1//MOTOR_SDK_ENABLE_DDS
  // 注册信号处理，便于 Ctrl+C 退出
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  try {
    // ---------- 创建 DDS 参与者和订阅端 ----------
    setenv(
      "CYCLONEDDS_URI",
      "<CycloneDDS><Domain><General><Interfaces>"
      "<NetworkInterface name=\"lo\"/>"
      "</Interfaces></General></Domain></CycloneDDS>",
      1
    );

    // ---------- 可选：CSV 记录（文件名使用“结束时间”，通过临时文件+重命名实现） ----------
    std::ofstream csv_file;
    std::filesystem::path csv_tmp_path;
    std::ofstream joystick_log_file;

    // 原始时间戳：Unix epoch，单位 0.01ms（10us）
    auto format_raw_timestamp_0p01ms = [&](const std::chrono::system_clock::time_point& tp) -> std::string {
      const auto us = std::chrono::duration_cast<std::chrono::microseconds>(tp.time_since_epoch()).count();
      const auto ticks_0p01ms = us / 10;  // 1 tick = 10us = 0.01ms
      return std::to_string(ticks_0p01ms);
    };
    auto format_raw_timestamp_0p01ms_now = [&]() -> std::string {
      return format_raw_timestamp_0p01ms(std::chrono::system_clock::now());
    };

    auto format_end_time_tag = [&]() -> std::string {
      const auto tp = std::chrono::system_clock::now();
      const auto tt = std::chrono::system_clock::to_time_t(tp);
      std::tm tm_local{};
#if defined(__linux__) || defined(__APPLE__)
      localtime_r(&tt, &tm_local);
#else
      tm_local = *std::localtime(&tt);
#endif
      char buf[32];
      std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm_local);
      return std::string(buf);
    };

    if (save_csv) {
      std::filesystem::create_directories(csv_dir);

      auto tmp_tag = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      csv_tmp_path = std::filesystem::path(csv_dir) /
                      ("monitor_tmp_" + std::to_string(tmp_tag) + ".csv");

      csv_file.open(csv_tmp_path, std::ios::out | std::ios::trunc);
      if (!csv_file.is_open()) {
        std::cerr << "[ERROR] Failed to open CSV tmp file: " << csv_tmp_path << std::endl;
        return 1;
      }

      const std::vector<std::string> state_labels = {
        "state_q", "state_dq", "state_tau_est", "state_temp0", "state_temp1"
      };
      const std::vector<std::string> cmd_labels = {
        "cmd_q", "cmd_dq", "cmd_kp", "cmd_kd"
      };
      const std::vector<std::string> imu_labels = {
        "imu_quat_w", "imu_quat_x", "imu_quat_y", "imu_quat_z",
        "imu_rpy_r", "imu_rpy_p", "imu_rpy_y",
        "imu_gyro_x", "imu_gyro_y", "imu_gyro_z",
        "imu_acc_x", "imu_acc_y", "imu_acc_z",
        "imu_temperature"
      };

      // 第 1 行：每个 slot 重复 state+cmd 的 slot 名，IMU 列使用 imu
      csv_file << "lowstate_timestamp_raw_0p01ms,lowcmd_timestamp_raw_0p01ms";
      for (int slot = 0; slot < 13; ++slot) {
        for (size_t k = 0; k < state_labels.size() + cmd_labels.size(); ++k) {
          csv_file << ",slot" << slot;
        }
      }
      for (size_t k = 0; k < imu_labels.size(); ++k) {
        csv_file << ",imu";
      }
      csv_file << "\n";

      // 第 2 行：每个 slot 内字段名（state + cmd），IMU 字段名直接追加
      csv_file << "lowstate_timestamp_raw_0p01ms,lowcmd_timestamp_raw_0p01ms";
      for (int slot = 0; slot < 13; ++slot) {
        for (const auto& lbl : state_labels) csv_file << "," << lbl;
        for (const auto& lbl : cmd_labels) csv_file << "," << lbl;
      }
      for (const auto& lbl : imu_labels) csv_file << "," << lbl;
      csv_file << "\n";

      csv_file.flush();
    }

    if (joystick_log_enabled) {
      std::filesystem::path joy_path(joystick_log_path);
      if (joy_path.has_parent_path() && !joy_path.parent_path().empty()) {
        std::filesystem::create_directories(joy_path.parent_path());
      }
      bool write_header = true;
      if (std::filesystem::exists(joystick_log_path)) {
        write_header = (std::filesystem::file_size(joystick_log_path) == 0);
      }
      joystick_log_file.open(joystick_log_path, std::ios::out | std::ios::app);
      if (!joystick_log_file.is_open()) {
        std::cerr << "[ERROR] Failed to open joystick log: " << joystick_log_path << std::endl;
        return 1;
      }
      if (write_header) {
        joystick_log_file << "# joystick_log: raw_timestamp_0p01ms,tick,wireless_remote[0..39] (decimal bytes)\n";
        joystick_log_file.flush();
      }
      std::cout << "[INFO] Joystick log: " << joystick_log_path << std::endl;
    }

    dds::domain::DomainParticipant participant(domain_id);
    dds::sub::Subscriber subscriber(participant);

    dds::topic::Topic<lyenbot_sdk::dds_types::LowState> state_topic_obj(participant, state_topic);
    dds::topic::Topic<lyenbot_sdk::dds_types::LowCmd> cmd_topic_obj(participant, cmd_topic);
    // dds::topic::Topic<lyenbot_sdk::dds_types::IMUState> imu_topic_obj(participant, imu_topic);

    dds::sub::DataReader<lyenbot_sdk::dds_types::LowState> state_reader(subscriber, state_topic_obj);
    dds::sub::DataReader<lyenbot_sdk::dds_types::LowCmd> cmd_reader(subscriber, cmd_topic_obj);
    // dds::sub::DataReader<lyenbot_sdk::dds_types::IMUState> imu_reader(subscriber, imu_topic_obj);

    std::cout << "[INFO] Waiting for messages..." << std::endl;

    // 共享缓存（由采集线程更新，显示线程读取）
    lyenbot_sdk::dds_types::LowState last_state;
    lyenbot_sdk::dds_types::LowCmd last_cmd;
    bool has_state = false;
    bool has_cmd = false;
    auto last_state_sample_time = std::chrono::system_clock::now();
    auto last_cmd_sample_time = std::chrono::system_clock::now();
    std::mutex data_mutex;

    RxStats rx_state;
    RxStats rx_cmd;

    const auto print_period = std::chrono::microseconds(
        static_cast<int64_t>(1000000.0f / print_rate));
    // ---------- 采集线程：高频 take，仅更新缓存 ----------
    std::thread collector([&]() {
      while (g_running) {
        bool got_any = false;
        auto state_samples = state_reader.take();
        for (const auto& sample : state_samples) {
          if (sample.info().valid()) {
            rx_state.OnRx();
            std::lock_guard<std::mutex> lock(data_mutex);
            last_state_sample_time = std::chrono::system_clock::now();
            last_state = sample.data();
            has_state = true;
            got_any = true;
          }
        }

        auto cmd_samples = cmd_reader.take();
        for (const auto& sample : cmd_samples) {
          if (sample.info().valid()) {
            rx_cmd.OnRx();
            std::lock_guard<std::mutex> lock(data_mutex);
            last_cmd_sample_time = std::chrono::system_clock::now();
            last_cmd = sample.data();
            has_cmd = true;
            got_any = true;
          }
        }

        if (!got_any) {
          std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
      }
    });

    // ---------- 显示/记录线程（主线程）：低频读取快照并输出 ----------
    const auto monitor_start = std::chrono::steady_clock::now();
    auto next_print_time = std::chrono::steady_clock::now();
    while (g_running) {
      next_print_time += print_period;
      std::this_thread::sleep_until(next_print_time);

      lyenbot_sdk::dds_types::LowState state_snapshot;
      lyenbot_sdk::dds_types::LowCmd cmd_snapshot;
      bool has_state_snapshot = false;
      bool has_cmd_snapshot = false;
      auto state_ts_snapshot = std::chrono::system_clock::now();
      auto cmd_ts_snapshot = std::chrono::system_clock::now();
      {
        std::lock_guard<std::mutex> lock(data_mutex);
        has_state_snapshot = has_state;
        has_cmd_snapshot = has_cmd;
        if (has_state_snapshot) {
          state_snapshot = last_state;
          state_ts_snapshot = last_state_sample_time;
        }
        if (has_cmd_snapshot) {
          cmd_snapshot = last_cmd;
          cmd_ts_snapshot = last_cmd_sample_time;
        }
      }

      const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - monitor_start).count();

      std::cout << "========== DDS Monitor [" << elapsed_ms << " ms] ==========\n";
      std::cout << std::fixed << std::setprecision(2);
      if (show_lowstate) {
        std::cout << "[STATS] LowState: " << rx_state.Count() << " msgs, "
                  << rx_state.AvgHzSinceFirst() << " Hz\n";
      }
      if (show_lowcmd) {
        std::cout << "[STATS] LowCmd: " << rx_cmd.Count() << " msgs, "
                  << rx_cmd.AvgHzSinceFirst() << " Hz\n";
      }

      if (show_lowstate && has_state_snapshot) {
        PrintLowStateDetailed(state_snapshot, true);
      }
      if (show_lowcmd && has_cmd_snapshot) {
        PrintLowCmdDetailed(cmd_snapshot, true);
      }

      std::cout << "===========================================\n";

      // 手柄原始数据写入独立 log（与显示节拍一致；CSV 仍不包含 wireless_remote）
      if (joystick_log_file.is_open() && show_lowstate && has_state_snapshot) {
        joystick_log_file << format_raw_timestamp_0p01ms_now();
        joystick_log_file << "," << state_snapshot.tick();
        const auto& wr = state_snapshot.wireless_remote();
        for (size_t b = 0; b < wr.size(); ++b) {
          joystick_log_file << "," << static_cast<unsigned int>(wr[b]);
        }
        joystick_log_file << "\n";
        joystick_log_file.flush();
      }

      if (save_csv && show_lowstate && show_lowcmd && has_state_snapshot && has_cmd_snapshot && csv_file.is_open()) {
        csv_file << format_raw_timestamp_0p01ms(state_ts_snapshot);
        csv_file << "," << format_raw_timestamp_0p01ms(cmd_ts_snapshot);
        csv_file << std::setprecision(9);

        const auto& imu = state_snapshot.imu_state();
        for (int slot = 0; slot < 13; ++slot) {
          const auto& ms = state_snapshot.motor_state()[slot];
          const auto& mc = cmd_snapshot.motor_cmd()[slot];
          csv_file << "," << ms.q();
          csv_file << "," << ms.dq();
          csv_file << "," << ms.tau_est();
          csv_file << "," << ms.temperature()[0];
          csv_file << "," << ms.temperature()[1];
          csv_file << "," << mc.q();
          csv_file << "," << mc.dq();
          csv_file << "," << mc.kp();
          csv_file << "," << mc.kd();
        }
        csv_file << "," << imu.quaternion()[0];
        csv_file << "," << imu.quaternion()[1];
        csv_file << "," << imu.quaternion()[2];
        csv_file << "," << imu.quaternion()[3];
        csv_file << "," << imu.rpy()[0];
        csv_file << "," << imu.rpy()[1];
        csv_file << "," << imu.rpy()[2];
        csv_file << "," << imu.gyroscope()[0];
        csv_file << "," << imu.gyroscope()[1];
        csv_file << "," << imu.gyroscope()[2];
        csv_file << "," << imu.accelerometer()[0];
        csv_file << "," << imu.accelerometer()[1];
        csv_file << "," << imu.accelerometer()[2];
        csv_file << "," << imu.temperature();
        csv_file << "\n";
        csv_file.flush();
      }
    }

    if (collector.joinable()) {
      collector.join();
    }

    std::cout << "\n[INFO] Stopping monitor" << std::endl;

    // 如果开启了 CSV 保存：重命名临时文件为 monitor+结束时间.csv
    if (save_csv && csv_file.is_open()) {
      csv_file.close();
      auto end_tag = format_end_time_tag();
      std::filesystem::path final_path =
          std::filesystem::path(csv_dir) / ("monitor_" + end_tag + ".csv");

      std::error_code ec;
      std::filesystem::rename(csv_tmp_path, final_path, ec);
      if (ec) {
        std::cerr << "[WARN] Failed to rename CSV tmp to final: " << ec.message()
                  << "\n tmp=" << csv_tmp_path << "\n final=" << final_path << std::endl;
      } else {
        std::cout << "[INFO] CSV saved: " << final_path << std::endl;
      }
    }

    if (joystick_log_file.is_open()) {
      joystick_log_file.close();
    }
  } catch (const dds::core::Exception& e) {
    std::cerr << "[ERROR] DDS Exception: " << e.what() << std::endl;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Exception: " << e.what() << std::endl;
    return 1;
  }
#else
  // 未开启 DDS 时编译仍通过，运行时提示需重新配置编译选项
  std::cerr << "[ERROR] DDS support not enabled. Rebuild with MOTOR_SDK_ENABLE_DDS=ON" << std::endl;
  return 1;
#endif

  return 0;
}
