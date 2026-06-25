/**
 * @file state_subscriber.cpp
 * @brief 订阅 LowState，按固定频率打印或写入 CSV（与部署文档中的 dds_state_subscriber 对应）。
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "lyenbot_sdk/dds_types.hpp"

#if MOTOR_SDK_ENABLE_DDS
#include <dds/dds.hpp>
#endif

namespace {

volatile bool g_running = true;

void SignalHandler(int) {
  g_running = false;
}

void PrintUsage(const char* prog) {
  std::cout << "Usage: " << prog << " [OPTIONS]\n"
            << "Options:\n"
            << "  --domain DOMAIN      DDS Domain ID (default: 0)\n"
            << "  --topic TOPIC        LowState topic (default: rt/low_state)\n"
            << "  --rate HZ            Print/log rate (default: 50)\n"
            << "  --slots SLOTS        e.g. 0,1,2 or 0-4 or all (default: first 4 slots)\n"
            << "  --log FILE           Append CSV rows to FILE\n"
            << "  -h, --help           Show this help\n";
}

std::set<int> ParseSlots(const std::string& slot_str) {
  std::set<int> slots;
  if (slot_str.empty() || slot_str == "all") {
    return slots;
  }
  size_t pos = 0;
  while (pos < slot_str.length()) {
    size_t comma_pos = slot_str.find(',', pos);
    std::string part = slot_str.substr(pos, comma_pos - pos);
    size_t dash_pos = part.find('-');
    if (dash_pos != std::string::npos) {
      int start = std::stoi(part.substr(0, dash_pos));
      int end = std::stoi(part.substr(dash_pos + 1));
      for (int i = start; i <= end; ++i) {
        slots.insert(i);
      }
    } else {
      slots.insert(std::stoi(part));
    }
    if (comma_pos == std::string::npos) {
      break;
    }
    pos = comma_pos + 1;
  }
  return slots;
}

#if MOTOR_SDK_ENABLE_DDS
void WriteCsvHeader(std::ofstream& out, const std::vector<int>& slot_list) {
  out << "wall_ms,tick";
  for (int s : slot_list) {
    out << ",s" << s << "_q,s" << s << "_dq,s" << s << "_tau";
  }
  out << "\n";
}

void PrintLine(std::ostream& out, const lyenbot_sdk::dds_types::LowState& st,
               const std::vector<int>& slot_list, int64_t wall_ms) {
  out << wall_ms << "," << st.tick();
  out << std::fixed << std::setprecision(5);
  for (int s : slot_list) {
    if (s < 0 || s >= 35) {
      continue;
    }
    const auto& ms = st.motor_state()[static_cast<size_t>(s)];
    out << "," << ms.q() << "," << ms.dq() << "," << ms.tau_est();
  }
  out << "\n";
}
#endif

}  // namespace

int main(int argc, char** argv) {
  int domain_id = 0;
  std::string state_topic = "rt/low_state";
  float print_rate = 50.0f;
  std::string slots_arg;
  std::string log_path;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      PrintUsage(argv[0]);
      return 0;
    }
    if (arg == "--domain" && i + 1 < argc) {
      domain_id = std::stoi(argv[++i]);
    } else if (arg == "--topic" && i + 1 < argc) {
      state_topic = argv[++i];
    } else if (arg == "--rate" && i + 1 < argc) {
      print_rate = std::stof(argv[++i]);
    } else if (arg == "--slots" && i + 1 < argc) {
      slots_arg = argv[++i];
    } else if (arg == "--log" && i + 1 < argc) {
      log_path = argv[++i];
    }
  }

  if (print_rate <= 0.0f) {
    print_rate = 50.0f;
  }

#if !MOTOR_SDK_ENABLE_DDS
  std::cerr << "[ERROR] DDS disabled in build. Rebuild with MOTOR_SDK_ENABLE_DDS=ON\n";
  return 1;
#else
  setenv(
      "CYCLONEDDS_URI",
      "<CycloneDDS><Domain><General><Interfaces>"
      "<NetworkInterface name=\"lo\"/>"
      "</Interfaces></General></Domain></CycloneDDS>",
      1);

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  std::set<int> slot_set = ParseSlots(slots_arg);
  std::vector<int> slot_list;
  if (slot_set.empty()) {
    for (int s = 0; s < 4; ++s) {
      slot_list.push_back(s);
    }
  } else {
    for (int s : slot_set) {
      if (s >= 0 && s < 35) {
        slot_list.push_back(s);
      }
    }
  }

  std::cout << "[INFO] dds_state_subscriber domain=" << domain_id
            << " topic=" << state_topic << " rate=" << print_rate << " Hz\n";

  try {
    dds::domain::DomainParticipant participant(domain_id);
    dds::sub::Subscriber subscriber(participant);
    dds::topic::Topic<lyenbot_sdk::dds_types::LowState> topic_obj(participant, state_topic);
    dds::sub::DataReader<lyenbot_sdk::dds_types::LowState> reader(subscriber, topic_obj);

    lyenbot_sdk::dds_types::LowState last_state;
    bool has_state = false;
    std::mutex mu;

    std::thread collector([&]() {
      while (g_running) {
        auto samples = reader.take();
        bool got = false;
        for (const auto& sample : samples) {
          if (sample.info().valid()) {
            std::lock_guard<std::mutex> lock(mu);
            last_state = sample.data();
            has_state = true;
            got = true;
          }
        }
        if (!got) {
          std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
      }
    });

    std::ofstream log_file;
    if (!log_path.empty()) {
      log_file.open(log_path, std::ios::out | std::ios::trunc);
      if (!log_file.is_open()) {
        std::cerr << "[ERROR] Failed to open log file: " << log_path << std::endl;
        return 1;
      }
      WriteCsvHeader(log_file, slot_list);
      std::cout << "[INFO] Logging to " << log_path << std::endl;
    }

    const auto period =
        std::chrono::microseconds(static_cast<int64_t>(1000000.0f / print_rate));
    auto next = std::chrono::steady_clock::now();
    while (g_running) {
      next += period;
      std::this_thread::sleep_until(next);

      lyenbot_sdk::dds_types::LowState snap;
      bool ok = false;
      {
        std::lock_guard<std::mutex> lock(mu);
        ok = has_state;
        if (ok) {
          snap = last_state;
        }
      }

      const auto wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count();

      if (ok) {
        PrintLine(std::cout, snap, slot_list, wall_ms);
        if (log_file.is_open()) {
          PrintLine(log_file, snap, slot_list, wall_ms);
          log_file.flush();
        }
      }
    }

    if (collector.joinable()) {
      collector.join();
    }
    if (log_file.is_open()) {
      log_file.close();
    }
  } catch (const dds::core::Exception& e) {
    std::cerr << "[ERROR] DDS Exception: " << e.what() << std::endl;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Exception: " << e.what() << std::endl;
    return 1;
  }

  std::cout << "[INFO] Stopping subscriber\n";
  return 0;
#endif
}
