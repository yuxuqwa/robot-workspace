#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include "cmd_keyboard_publisher_param.h"
#include <unitree/robot/channel/channel_publisher.hpp>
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

using LowCmd_t = unitree::robot::g1::publisher::LowCmd;

int main(int argc, char* argv[]) {
    param::helper(argc, argv);

    // Setup signal handler
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    unitree::robot::ChannelFactory::Instance()->Init(param::config.domain_id, param::config.interface);

  // Note: If you encounter assertion failures, ensure LD_LIBRARY_PATH
  // includes ~/.local/lyenbot_deps/lib or use the provided startup scripts
  try {
    std::shared_ptr<LowCmd_t> lowcmd = std::make_shared<LowCmd_t>(param::config.cmd_topic); //("rt/lowcmd");

    /*
    spdlog::info("Waiting for connection to robot...");

    lowstate->wait_for_connection();
    spdlog::info("Connected to robot.");

    lowcmd->msg_.mode_machine() = ROBOT_ID; // 23dof
    if(!lowcmd->check_mode_machine(lowstate)) {
        spdlog::critical("Unmatched robot type.");
        exit(-1);
    }
    */

    // Wait a bit more for writer to be fully initialized
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::mutex cmd_mutex;
    uint32_t tick = 0;
    int last_slot = -1;
    int last_mode = 0;
    float last_q = 0.0f;

    struct SineState {
      bool enabled = false;
      int slot = 0;
      float amp = 0.0f;
      float freq = 0.0f;
      float bias = 0.0f;
      float phase_rad = 0.0f;
      std::chrono::steady_clock::time_point start_time;
    } sine;

    // Keyboard input thread - use blocking getline
    // Note: getline will block until Enter is pressed, which is the expected behavior

    std::thread input_thread([&]() {
      std::string line;
      while (g_running) {
        // Use blocking getline - waits for user to press Enter
        if (std::getline(std::cin, line)) {
          if (!g_running) break;

          std::istringstream iss(line);
          std::string command;
          iss >> command;

          if (command.empty()) continue;


            int slot = -1;
            int mode = 0;
            float q = 0.0f;
            {
                std::lock_guard<std::mutex> lock(cmd_mutex);
                ++tick;

                if (command == "enable") {
                    if (!(iss >> slot) || slot < 0 || slot >= 35) {
                      std::cout << "[WARN] Invalid slot: " << slot << std::endl;
                      continue;
                    }
                    mode = 1;
                    std::cout << "[INFO] Enabled slot " << slot << " (tick=" << tick << ")" << std::endl;
                } else if (command == "disable") {
                    if (!(iss >> slot) || slot < 0 || slot >= 35) {
                    std::cout << "[WARN] Invalid slot: " << slot << std::endl;
                    continue;
                    }
                    mode = 0;
                    std::cout << "[INFO] Disabled slot " << slot << " (tick=" << tick << ")" << std::endl;
                } else if (command == "pos") {
                    if (!(iss >> slot >> q) || slot < 0 || slot >= 35) {
                    std::cout << "[WARN] Invalid slot or position" << std::endl;
                    continue;
                    }
                    mode = 1;
                    std::cout << "[INFO] Set slot " << slot << " position to " << q
                            << " (tick=" << tick << ")" << std::endl;
                } else if (command == "sin") {
                    float amp, freq, bias, phase_deg = 0.0f;
                    if (!(iss >> slot >> amp >> freq >> bias)) {
                    std::cout << "[WARN] Usage: sin <slot> <amp> <freq_hz> <bias> [phase_deg]" << std::endl;
                    continue;
                    }
                    if (iss >> phase_deg) {
                    // optional phase provided
                    }
                    if (slot < 0 || slot >= 35 || freq < 0.0f) {
                    std::cout << "[WARN] Invalid slot or freq" << std::endl;
                    continue;
                    }
                    sine.enabled = true;
                    sine.slot = slot;
                    sine.amp = amp;
                    sine.freq = freq;
                    sine.bias = bias;
                    sine.phase_rad = phase_deg * static_cast<float>(M_PI) / 180.0f;
                    sine.start_time = std::chrono::steady_clock::now();

                    mode = 1;

                    std::cout << "[INFO] Start sine slot " << slot
                            << " q(t)=bias+amp*sin(2πft+phase) amp=" << amp
                            << " bias=" << bias << " freq=" << freq
                            << "Hz phase_deg=" << phase_deg
                            << " (tick=" << tick << ")" << std::endl;
                } else if (command == "sin_stop") {
                    sine.enabled = false;
                    std::cout << "[INFO] Stop sine (tick=" << tick << ")" << std::endl;
                } else {
                    std::cout << "[WARN] Unknown command: " << command
                            << ". Supported: enable/disable/pos/sin/sin_stop" << std::endl;
                    continue;
                }
            }

            if (slot == -1)
                continue;

            {
                lowcmd->msg_.motor_cmd()[slot].q() = q;
                lowcmd->msg_.motor_cmd()[slot].mode() = mode;
                lowcmd->unlockAndPublish();
                std::cout << "[DEBUG] Published command immediately from input thread." << std::endl;
            }

        } else {
          // EOF or error reading
          if (std::cin.eof()) {
            std::cout << "\n[INFO] EOF detected, exiting..." << std::endl;
          } else if (!std::cin.good()) {
            std::cout << "\n[INFO] Input stream error, exiting..." << std::endl;
          }
          break;
        }
      }
    });

    // Main loop: periodically publish command to keep it alive
    const auto publish_period = std::chrono::milliseconds(5);  // 200Hz
    while (g_running) {

        int slot = -1;
        int mode = 0;
        float q = 0.0f;

        {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            auto now = std::chrono::steady_clock::now();
            if (sine.enabled) {
                double t = std::chrono::duration<double>(now - sine.start_time).count();
                double q = static_cast<double>(sine.bias) +
                            static_cast<double>(sine.amp) *
                                std::sin(2.0 * M_PI * static_cast<double>(sine.freq) * t +
                                        static_cast<double>(sine.phase_rad));
                if (tick == 0) {
                    tick = 1;  // ensure publishing starts
                } else {
                    ++tick;
                }

                slot = sine.slot;
                mode = 1;
                q = static_cast<float>(q);

                last_slot = slot;
                last_mode = mode;
                last_q = q;

            } else if (tick > 0) {  // Only publish if we've received at least one command

                slot = last_slot;
                mode = last_mode;
                q = last_q;
            }
        }

        if (slot == -1)
            continue;

        {
            lowcmd->msg_.motor_cmd()[slot].q() = q;
            lowcmd->msg_.motor_cmd()[slot].mode() = mode;
            lowcmd->unlockAndPublish();
            std::cout << "[DEBUG] Published command immediately." << std::endl;
        }


        std::this_thread::sleep_for(publish_period);
    }

    // Wait for input thread to finish
    if (input_thread.joinable()) {
      input_thread.join();
    }
    std::cout << "\n[INFO] Stopping publisher" << std::endl;
  } catch (const dds::core::Exception& e) {
    std::cerr << "[ERROR] DDS Exception: " << e.what() << std::endl;
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Exception: " << e.what() << std::endl;
    return 1;
  }

  return 0;
}
