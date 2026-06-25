/**
 * @file cmd_keyboard_publisher.cpp
 * @brief 从 stdin 读取命令并发布 LowCmd（与部署文档中的 dds_cmd_publisher 对应）。
 *
 * 支持的命令：enable <slot> | disable <slot> | pos <slot> <q_rad>
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "lyenbot_sdk/crc32_unitree.hpp"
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
            << "  --topic TOPIC        LowCmd topic (default: rt/low_cmd)\n"
            << "  --no-crc             Do not fill crc field (testing only)\n"
            << "  -h, --help           Show this help\n"
            << "\n"
            << "stdin commands:\n"
            << "  enable <slot>        mode=1 for motor_cmd[slot]\n"
            << "  disable <slot>       mode=0\n"
            << "  pos <slot> <q>       set position q (rad), mode=1\n";
}

#if MOTOR_SDK_ENABLE_DDS
void ZeroLowCmd(lyenbot_sdk::dds_types::LowCmd* msg) {
  msg->mode_pr(0);
  msg->mode_machine(0);
  for (size_t i = 0; i < 35; ++i) {
    msg->motor_cmd()[i].mode(0);
    msg->motor_cmd()[i].q(0.0f);
    msg->motor_cmd()[i].dq(0.0f);
    msg->motor_cmd()[i].tau(0.0f);
    msg->motor_cmd()[i].kp(0.0f);
    msg->motor_cmd()[i].kd(0.0f);
  }
  msg->crc(0);
}
#endif

}  // namespace

int main(int argc, char** argv) {
  int domain_id = 0;
  std::string cmd_topic = "rt/low_cmd";
  bool use_crc = true;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      PrintUsage(argv[0]);
      return 0;
    }
    if (arg == "--domain" && i + 1 < argc) {
      domain_id = std::stoi(argv[++i]);
    } else if (arg == "--topic" && i + 1 < argc) {
      cmd_topic = argv[++i];
    } else if (arg == "--no-crc") {
      use_crc = false;
    }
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

  lyenbot_sdk::dds_types::LowCmd msg;
  ZeroLowCmd(&msg);
  std::mutex msg_mu;

  std::cout << "[INFO] dds_cmd_publisher domain=" << domain_id << " topic=" << cmd_topic
            << " crc=" << (use_crc ? "on" : "off") << "\n";
  std::cout << "[INFO] Type commands: enable <slot> | disable <slot> | pos <slot> <q>\n";

  try {
    dds::domain::DomainParticipant participant(domain_id);
    dds::pub::Publisher publisher(participant);
    dds::topic::Topic<lyenbot_sdk::dds_types::LowCmd> topic_obj(participant, cmd_topic);
    dds::pub::DataWriter<lyenbot_sdk::dds_types::LowCmd> writer(publisher, topic_obj);

    std::thread input_thread([&]() {
      std::string line;
      while (g_running && std::getline(std::cin, line)) {
        std::istringstream iss(line);
        std::string cmd;
        iss >> cmd;
        if (cmd.empty()) {
          continue;
        }

        int slot = -1;
        float q = 0.0f;
        if (cmd == "enable") {
          if (!(iss >> slot) || slot < 0 || slot >= 35) {
            std::cout << "[WARN] Invalid slot\n";
            continue;
          }
          std::lock_guard<std::mutex> lock(msg_mu);
          msg.motor_cmd()[static_cast<size_t>(slot)].mode(1);
          std::cout << "[INFO] Enabled slot " << slot << "\n";
        } else if (cmd == "disable") {
          if (!(iss >> slot) || slot < 0 || slot >= 35) {
            std::cout << "[WARN] Invalid slot\n";
            continue;
          }
          std::lock_guard<std::mutex> lock(msg_mu);
          msg.motor_cmd()[static_cast<size_t>(slot)].mode(0);
          std::cout << "[INFO] Disabled slot " << slot << "\n";
        } else if (cmd == "pos") {
          if (!(iss >> slot >> q) || slot < 0 || slot >= 35) {
            std::cout << "[WARN] Usage: pos <slot> <q_rad>\n";
            continue;
          }
          std::lock_guard<std::mutex> lock(msg_mu);
          msg.motor_cmd()[static_cast<size_t>(slot)].mode(1);
          msg.motor_cmd()[static_cast<size_t>(slot)].q(q);
          std::cout << "[INFO] slot " << slot << " pos=" << q << " rad\n";
        } else {
          std::cout << "[WARN] Unknown command: " << cmd << "\n";
        }
      }
      if (std::cin.eof()) {
        std::cout << "[INFO] EOF, exiting input thread\n";
      }
      g_running = false;
    });

    const auto pub_period = std::chrono::milliseconds(5);  // 200 Hz
    while (g_running) {
      lyenbot_sdk::dds_types::LowCmd out;
      {
        std::lock_guard<std::mutex> lock(msg_mu);
        out = msg;
      }
      if (use_crc) {
        out.crc(lyenbot_sdk::crc32_unitree::ComputeLowCmd(out));
      }
      writer.write(out);
      std::this_thread::sleep_for(pub_period);
    }

    if (input_thread.joinable()) {
      input_thread.join();
    }
  } catch (const dds::core::Exception& e) {
    std::cerr << "[ERROR] DDS Exception: " << e.what() << std::endl;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Exception: " << e.what() << std::endl;
    return 1;
  }

  std::cout << "[INFO] Stopping publisher\n";
  return 0;
#endif
}
