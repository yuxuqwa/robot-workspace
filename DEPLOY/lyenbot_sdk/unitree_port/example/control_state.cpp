#include <atomic>
#include <chrono>
#include <cmath>
#include <math.h>
#include <cstdlib>
#include <csignal>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include "control_state_param.h"
#include <unitree_joystick_dsl.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/dds_wrapper/robots/g1/g1.h>

namespace {
volatile bool g_running = true;

void SignalHandler(int) {
  g_running = false;
}

}  // namespace

using LowCmd_t = unitree::robot::g1::publisher::LowCmd;
using LowState_t = unitree::robot::g1::subscription::LowState;


int main(int argc, char* argv[]) {
    param::helper(argc, argv);
    std::set<int> slots_to_show = param::ParseSlots(param::config.slots_str);
    const auto print_period = std::chrono::microseconds(
        static_cast<int64_t>(1000000.0f / param::config.print_rate));

    auto last_print_time = std::chrono::steady_clock::now();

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

    // Setup signal handler
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    unitree::robot::ChannelFactory::Instance()->Init(param::config.domain_id, param::config.interface);

    // step 1: initialize subscriber to receive LowState messages
    std::shared_ptr<LowCmd_t> lowcmd = std::make_shared<LowCmd_t>(); //("rt/lowcmd");
    std::shared_ptr<LowState_t> lowstate = std::make_shared<LowState_t>(); //("rt/low_state");

    spdlog::info("Waiting for connection to robot...");

    lowcmd->msg_.mode_machine() = param::config.robot_id; // 23dof
    if(!lowcmd->check_mode_machine(lowstate)) {
        spdlog::critical("Unmatched robot type.");
        exit(-1);
    }


    std::function<bool()> command_checks;
    {
        std::string update_command = "RT + Y.on_pressed";
        unitree::common::dsl::Parser p(update_command);
        auto ast = p.Parse();
        auto func = unitree::common::dsl::Compile(*ast);
        command_checks = [func, lowstate]()->bool{ return func(lowstate->joystick); };
    }

    struct SineState {
        bool enabled = false;
        int slot = 0;
        float amp = 0.0f;
        float freq = 0.0f;
        float bias = 0.0f;
        float phase_rad = 0.0f;
        std::chrono::steady_clock::time_point start_time;
    };

    struct CmdState {
        uint32_t tick = 0;
        int slot = -1;
        int mode = 0;
        float q = 0.0f;
    };

    struct Context {
        std::mutex cmd_mutex;
        CmdState last_cmd;
        SineState sine;
    } context;

    // main loop
    const auto publish_period = std::chrono::milliseconds(20);  // 50Hz

    int command_mode = -1;
    while (g_running) {

        int slot = -1;
        int mode = 0;
        double q = INFINITY;

        auto now = std::chrono::steady_clock::now();
        {
            lowstate->update();
            if (command_checks()) {
                command_mode ++;
                command_mode = command_mode % 5;

                std::cout << "[INFO] Command mode changed to " << command_mode << std::endl;

                switch(command_mode) {
                    case 0: {  // enable
                        slot = 0;
                        mode = 1;
                        q = 0.1;
                        break;
                    }
                    case 1: {  // disable
                        slot = 0;
                        mode = 0;
                        break;
                    }
                    case 2: {  // pos
                        slot = 0;
                        mode = 1;
                        q = -0.1;
                        break;
                    }
                    case 3: { // sine
                        float amp = 1.0f;
                        float freq = 10.0f;
                        float bias = 0.3f;
                        float phase_deg = 0.1f;
                        context.sine.enabled = true;
                        context.sine.slot = 0;
                        context.sine.amp = amp;
                        context.sine.freq = freq;
                        context.sine.bias = bias;
                        context.sine.phase_rad = phase_deg * static_cast<float>(M_PI) / 180.0f;
                        context.sine.start_time = std::chrono::steady_clock::now();

                        break;
                    }
                    case 4: { // stop sine
                        context.sine.enabled = false;
                        break;
                    }
                }
            }

            auto now2 = std::chrono::steady_clock::now();
            if (now2 - last_print_time >= print_period) {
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
                    }

                    for(int i(0); i<3; i++) {
                        out_message << " IMU Accel[" << i << "]=" << std::setprecision(4)
                                    << lowstate->msg_.imu_state().accelerometer()[i] << " ";
                    }
                    out_message << std::endl;

                    for(int i(0); i<4; i++) {
                        out_message << " IMU quat_w[" << i << "]=" << std::setprecision(4)
                                    << lowstate->msg_.imu_state().quaternion()[i] << " ";
                    }
                    // project_gravity_body
                    out_message << std::endl;
                }
                std::cout << out_message.str();
                last_print_time = now2;
            }
        }

        {
            std::lock_guard<std::mutex> lock(context.cmd_mutex);
            if (context.sine.enabled) {
                double t = std::chrono::duration<double>(now - context.sine.start_time).count();
                q = static_cast<double>(context.sine.bias) +
                            static_cast<double>(context.sine.amp) *
                                std::sin(2.0 * M_PI * static_cast<double>(context.sine.freq) * t +
                                        static_cast<double>(context.sine.phase_rad));

                ++context.last_cmd.tick;

                slot = context.sine.slot;
                mode = 1;

                context.last_cmd.slot = slot;
                context.last_cmd.mode = mode;
                context.last_cmd.q = q;

            } else if (context.last_cmd.tick > 0) {  // Only publish if we've received at least one command
                slot = context.last_cmd.slot;
                mode = context.last_cmd.mode;
                q = context.last_cmd.q;
            }
        }

        if (slot == -1)
            continue;

        {
            if (!std::isinf(q)) {
                lowcmd->msg_.motor_cmd()[slot].q() = static_cast<float>(q);
            }
            lowcmd->msg_.motor_cmd()[slot].mode() = mode;
            lowcmd->unlockAndPublish();
        }
        std::this_thread::sleep_for(publish_period);
    }

    std::cout << "\n[INFO] Stopping publisher" << std::endl;
}
