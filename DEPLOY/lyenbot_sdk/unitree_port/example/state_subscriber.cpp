#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>


#include "state_subscriber_param.h"
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/dds_wrapper/robots/g1/g1.h>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>

namespace {
volatile bool g_running = true;

void SignalHandler(int) {
  g_running = false;
}
}  // namespace

std::set<int> ParseSlots(const std::string& slot_str) {
  std::set<int> slots;
  if (slot_str.empty() || slot_str == "all") {
    return slots;  // Empty means show first 4
  }

  size_t pos = 0;
  while (pos < slot_str.length()) {
    size_t comma_pos = slot_str.find(',', pos);
    std::string part = slot_str.substr(pos, comma_pos - pos);

    size_t dash_pos = part.find('-');
    if (dash_pos != std::string::npos) {
      // Range format: 0-5
      int start = std::stoi(part.substr(0, dash_pos));
      int end = std::stoi(part.substr(dash_pos + 1));
      for (int i = start; i <= end; ++i) {
        slots.insert(i);
      }
    } else {
      // Single number
      slots.insert(std::stoi(part));
    }

    if (comma_pos == std::string::npos) {
      break;
    }
    pos = comma_pos + 1;
  }
  return slots;
}

using LowState_t = unitree::robot::g1::subscription::LowState;

int main(int argc, char* argv[]) {
  // Parse arguments
  param::helper(argc, argv);

  std::set<int> slots_to_show = ParseSlots(param::config.slots_str);

  // 打开日志文件（如果指定）
  std::ofstream log_stream;
  bool logging_enabled = !param::config.log_file.empty();
  if (logging_enabled) {
    log_stream.open(param::config.log_file, std::ios::out | std::ios::trunc);
    if (!log_stream.is_open()) {
      std::cerr << "[ERROR] Failed to open log file: " << param::config.log_file << std::endl;
      return 1;
    }
    // 写入 CSV 表头（可直接粘贴到 Excel）
    log_stream << "Timestamp(ms),Tick,Slot,Mode,q_cmd(rad),q(rad),dq(rad/s),tau(Nm)\n";
    log_stream.flush();
  }

  std::cout << "[INFO] Connecting to DDS Domain " << param::config.domain_id
            << ", StateTopic: " << param::config.topic
            << ", CmdTopic: " << param::config.cmd_topic << std::endl;
  std::cout << "[INFO] Print rate: " << param::config.print_rate << " Hz" << std::endl;
  if (slots_to_show.empty()) {
    std::cout << "[INFO] Displaying first 4 slots" << std::endl;
  } else {
    std::cout << "[INFO] Displaying slots: ";
    for (int s : slots_to_show) {
      std::cout << s << " ";
    }
    std::cout << std::endl;
  }
  if (logging_enabled) {
    std::cout << "[INFO] Logging to: " << param::config.log_file << std::endl;
  }

  // Setup signal handler
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  unitree::robot::ChannelFactory::Instance()->Init(param::config.domain_id, param::config.interface);

  try {
    // Create DDS entities
    std::shared_ptr<LowState_t> lowstate = std::make_shared<LowState_t>(param::config.topic); //("rt/lowstate");

    spdlog::info("Waiting for connection ...");
    lowstate->wait_for_connection();
    spdlog::info("Connected to state.");

    std::cout << "[INFO] Waiting for LowState messages..." << std::endl;

    const auto print_period = std::chrono::microseconds(
        static_cast<int64_t>(1000000.0f / param::config.print_rate));
    auto last_print_time = std::chrono::steady_clock::now();
    auto start_time = std::chrono::steady_clock::now();

    while (g_running) {
      // Try to read command messages
      lowstate->update();

      std::vector<int> display_slots;
      if (slots_to_show.empty()) {
        // Show first 4 slots
        for (int i = 0; i < 4 && i < 35; ++i) {
          display_slots.push_back(i);
        }
      } else {
        for (int s : slots_to_show) {
          if (s >= 0 && s < 35) {
            display_slots.push_back(s);
          }
        }
      }

      auto now = std::chrono::steady_clock::now();
      if (now - last_print_time >= print_period) {
        // Calculate timestamp (milliseconds since start)
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - start_time).count();


        // Try to read state messages
        std::stringstream out_message;
        {
          out_message << "LowState tick=" << lowstate->msg_.tick() << std::endl;
          for (int slot : display_slots) {

            const auto& ms = lowstate->msg_.motor_state()[slot];
            bool has_data = (ms.q() != 0.0f || ms.dq() != 0.0f ||
                            ms.tau_est() != 0.0f || ms.vol() != 0.0f ||
                            ms.temperature()[0] != 0);
            char marker = has_data ? '+' : '-';

            out_message << std::fixed
                      << marker << " slot " << std::showpos << std::setw(2) << std::setfill('0') << slot
                      << ": mode=" << static_cast<int>(ms.mode())
                      << " q=" << std::setprecision(3) << ms.q()
                      << " dq=" << std::setprecision(3) << ms.dq()
                      << " tau=" << std::setprecision(2) << ms.tau_est()
                      << std::dec << std::endl;

            if (logging_enabled && log_stream.is_open()) {
                // CSV 格式：时间戳,tick,slot,mode,q_cmd,q,dq,tau
                // 注意：使用逗号分隔，数值格式固定，便于 Excel 导入
                log_stream << std::fixed << std::setprecision(3)
                          << elapsed << ","
                          << lowstate->msg_.tick() << ","
                          << slot << ","
                          << static_cast<int>(ms.mode()) << ","
                          << ms.q() << ","
                          << ms.dq() << ","
                          << std::setprecision(2) << ms.tau_est() << "\n";
            }

          }
        }
        std::cout << out_message.str();

        // Flush log file periodically
        if (logging_enabled && log_stream.is_open()) {
          log_stream.flush();
        }

        last_print_time = now;

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  } catch (const dds::core::Exception& e) {
    std::cerr << "[ERROR] DDS Exception: " << e.what() << std::endl;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Exception: " << e.what() << std::endl;
    return 1;
  }

  std::cout << "\n[INFO] Stopping subscriber" << std::endl;
  if (logging_enabled && log_stream.is_open()) {
    log_stream.close();
    std::cout << "[INFO] Log file saved: " << param::config.log_file << std::endl;
  }
  return 0;
}
