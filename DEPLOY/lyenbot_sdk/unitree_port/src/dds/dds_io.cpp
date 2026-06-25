#include "lyenbot_sdk/dds/dds_io.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <sstream>

#include "lyenbot_sdk/dds_types.hpp"
#include "lyenbot_sdk/motor/ankle_kinematics.hpp"
#include "lyenbot_sdk/types.hpp"

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
// #include <unitree/dds_wrapper/robots/go2/go2.h>
#include <unitree/dds_wrapper/robots/g1/g1.h>

#include <physics_joystick.h>

using unitree::robot::g1::publisher::LowState;
using unitree::robot::g1::subscription::LowCmd;
// using unitree::robot::go2::publisher::WirelessController;

namespace lyenbot_sdk
{

    struct DdsContext
    {
        std::shared_ptr<LowCmd> lowcmd_;
        std::unique_ptr<LowState> lowstate_;
        bool init_done_ = false;  // 初始化完成标志，确保读取状态时第一帖 不改变 ankle dq
         // 缓存 ankle 位置，用于计算 dq 时的差分；索引为 slot，单位为 rad。
        std::map<int, float> ankle_q_cache_{};

        // std::unique_ptr<WirelessController> wireless_controller_;
        // std::shared_ptr<unitree::common::UnitreeJoystick> joystick_ = nullptr;

        explicit DdsContext(const DdsConfig &cfg)
        {
          const JoyStickConfig &joystick_config = cfg.joystick;
          std::shared_ptr<unitree::common::UnitreeJoystick> joystick = nullptr;

          if(joystick_config.use_joystick == 1) {
            if(joystick_config.joystick_type == "xbox") {
                joystick = std::make_shared<XBoxJoystick>(joystick_config.joystick_device, joystick_config.joystick_bits);

                std::cerr << "joystick type: " << joystick_config.joystick_type << " device: " << joystick_config.joystick_device << " bits: " << joystick_config.joystick_bits << std::endl;

            } else if(joystick_config.joystick_type == "switch") {
                joystick = std::make_shared<SwitchJoystick>(joystick_config.joystick_device, joystick_config.joystick_bits);
            } else {
                std::cerr << "Unsupported joystick type: " << joystick_config.joystick_type << std::endl;
                exit(EXIT_FAILURE);
            }
          }

          lowcmd_ = std::make_shared<LowCmd>();
          lowstate_ = std::make_unique<LowState>();
          lowstate_->joystick = joystick;

          // wireless_controller_ = std::make_unique<WirelessController>();
          // wireless_controller_->joystick = joystick;

          std::cout << "[INFO] DdsContext: " << cfg.domain_id << " || " << cfg.interface << " || " << cfg.cmd_topic << " || " << cfg.state_topic << std::endl;
        }

        ~DdsContext()
        {
            lowcmd_.reset();
            lowstate_.reset();
        }
    };

  bool DdsBridge::Init(const DdsConfig &cfg, const SafetyConfig &timing, SharedData *shared, std::string *err)
  {
    if (!shared)
    {
      if (err)
      {
        *err = "shared data is null";
      }
      return false;
    }
    cfg_ = cfg;
    timing_ = timing;
    shared_ = shared;
    if (err)
    {
      err->clear();
    }

    // step 1 : 初始化 ChannelFactory
    unitree::robot::ChannelFactory::Instance()->Init(cfg.domain_id, cfg.interface);
    //
    context_ = new DdsContext(cfg_);

    DdsContext *pctx = static_cast<DdsContext *>(context_);

    auto *g1_lowstate = dynamic_cast<unitree::robot::g1::publisher::LowState *>(pctx->lowstate_.get());
    if (g1_lowstate)
    {
      g1_lowstate->msg_.mode_machine() = cfg.robot_id;
    }

    return true;
  }

  void DdsBridge::Start()
  {
    stop_.store(false);
    // 两个专用线程：命令接收 + 状态发布。
    rx_th_ = std::thread(&DdsBridge::CmdRxLoop, this);
    tx_th_ = std::thread(&DdsBridge::StateTxLoop, this);
  }

  void DdsBridge::Stop()
  {
    stop_.store(true);
    if (rx_th_.joinable())
    {
      rx_th_.join();
    }
    if (tx_th_.joinable())
    {
      tx_th_.join();
    }
    if (context_)
    {
      DdsContext *pctx = static_cast<DdsContext *>(context_);
      delete pctx;
      context_ = nullptr;
    }
  }

  void DdsBridge::CmdRxLoop()
  {
    // DDS 命令接收线程启动（静默模式，不输出日志）
    // 每个 DDS 线程独立持有实体，避免跨线程访问 DDS 对象。
    DdsContext *pctx = static_cast<DdsContext *>(context_);

    while (!stop_.load())
    {
      const uint64_t now = NowNs();
      // 正常命令接收（静默模式，不输出日志）
      {
        std::lock_guard<std::mutex> lock((*pctx).lowcmd_->mutex_);

        auto &msg = (*pctx).lowcmd_->msg_;    //recieve  control message

        shared_->UpdateModePr(msg.mode_pr());

        float rad2deg = 180.0 / 3.14159;
        int ankleleft_pitch = 4;
        int ankleleft_roll = 5;
        int ankleright_pitch = 10;
        int ankleright_roll = 11;

        float cmd4 = msg.motor_cmd()[ankleleft_pitch].q();
        float cmd5 = msg.motor_cmd()[ankleleft_roll].q();
        float cmd10 = msg.motor_cmd()[ankleright_pitch].q();
        float cmd11 = msg.motor_cmd()[ankleright_roll].q();

        std::stringstream buffer;
//#define PRINT_BUFFER
#ifdef PRINT_BUFFER
        buffer << "cmd id:  "  << ankleleft_pitch << "  " << cmd4 * rad2deg << std::endl;
        buffer << "cmd id:  "  << ankleleft_roll << "  " << cmd5 * rad2deg << std::endl;
        buffer << "cmd id:  "  << ankleright_pitch << "  " << cmd10 * rad2deg << std::endl;
        buffer << "cmd id:  "  << ankleright_roll << "  " << cmd11 * rad2deg << std::endl;
#endif

        if (msg.mode_pr() == 0) {
          AnkleSlots left;
          AnkleSlots right;
          shared_->GetAnkleSlots(true, &left);
          shared_->GetAnkleSlots(false, &right);
          std::array<bool, kSlotCount> handled{};
          auto handle_ankle = [&](const AnkleSlots &group) {
            if (!group.valid) {
              return;
            }
            handled[group.pitch_slot] = true;
            handled[group.roll_slot] = true;
            auto pitch_cmd = msg.motor_cmd()[group.pitch_slot];
            auto roll_cmd = msg.motor_cmd()[group.roll_slot];
            const auto pitch_map = shared_->GetMotorOutputMap(group.pitch_slot);
            const auto roll_map = shared_->GetMotorOutputMap(group.roll_slot);
            // pitch_cmd.q(pitch_cmd.q() * pitch_map.scale + pitch_map.offset);
            // roll_cmd.q(roll_cmd.q() * roll_map.scale + roll_map.offset);
            shared_->UpdateParallelCmd(group.pitch_slot, pitch_cmd, now);
            shared_->UpdateParallelCmd(group.roll_slot, roll_cmd, now);

            static AnkleKinematicsSolver solver;
            AnkleInput in{};
            in.left = group.left;
            in.pitch = pitch_cmd.q();
            in.roll = roll_cmd.q();
            AnkleMotorOutput out{};
            if (solver.Solve(SolveMode::kAnalytic, in, &out)) {
              auto motor_pitch_cmd = pitch_cmd;
              auto motor_roll_cmd = roll_cmd;
              float motor_pitch = out.proximal;
              float motor_roll = out.distal;

              //  motor_pitch_cmd.q(motor_pitch);
             //  motor_roll_cmd.q(motor_roll);
#ifdef PRINT_BUFFER
             buffer << "solved  pitch roll :" <<
              (motor_pitch * pitch_map.scale + pitch_map.offset)  * rad2deg << "   " <<
              (motor_roll* roll_map.scale + roll_map.offset)  * rad2deg << "   " << std::endl;
#endif
              motor_pitch_cmd.q(motor_pitch  * pitch_map.scale + pitch_map.offset);
              motor_roll_cmd.q(motor_roll * roll_map.scale + roll_map.offset);


              shared_->UpdateCmd(group.pitch_slot, motor_pitch_cmd, now);
              shared_->UpdateCmd(group.roll_slot, motor_roll_cmd, now);
            }
          };

          handle_ankle(left);
          handle_ankle(right);

          for (int slot = 0; slot < kSlotCount; ++slot) {
            if (handled[slot]) {
              continue;
            }
            auto cmd = msg.motor_cmd()[slot];
            const auto map = shared_->GetMotorOutputMap(slot);
            cmd.q(cmd.q() * map.scale + map.offset);
            shared_->UpdateCmd(slot, cmd, now);
          }
        } else {
          for (int slot = 0; slot < kSlotCount; ++slot) {
            auto cmd = msg.motor_cmd()[slot];
            const auto map = shared_->GetMotorOutputMap(slot);
            cmd.q(cmd.q() * map.scale + map.offset);
            shared_->UpdateCmd(slot, cmd, now);
          }
        }
#ifdef PRINT_BUFFER
        std::cout << buffer.str();
#endif
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void DdsBridge::StateTxLoop()
  {
    // DDS 状态发布线程启动（静默模式，不输出日志）
    DdsContext *pctx = static_cast<DdsContext *>(context_);

    const int control_hz = std::max(1, timing_.control_hz);
    float t_step=  1.0 / control_hz;;
    const auto period = std::chrono::microseconds(1000000 / control_hz);

    uint32_t tick = 0;

    while (!stop_.load())
    {
      const auto t0 = std::chrono::steady_clock::now();

      if((*pctx).lowstate_->joystick) { (*pctx).lowstate_->joystick->update(); }

      // 组装 LowState 快照；未使用字段保持为 0。
      dds_types::LowState msg;
      shared_->SnapshotLowState(&msg);
      msg.tick(++tick);
//      std::cout<<"msg:"<<msg.motor_state()<<std::endl;

        float rad2deg = 180.0 / 3.14159;
        std::stringstream buffer;

        AnkleSlots left;
        AnkleSlots right;
        shared_->GetAnkleSlots(true, &left);
        shared_->GetAnkleSlots(false, &right);


        if (msg.mode_pr() == 0) {

          std::array<bool, kSlotCount> handled{};
          auto handle_motor = [&](const AnkleSlots &group) {

            if (!group.valid) {
              return;
            }
            float proximal_q = msg.motor_state()[group.proximal_slot].q();
            float proximal_dq = msg.motor_state()[group.proximal_slot].dq();

            float distal_q = msg.motor_state()[group.distal_slot].q();
            float distal_dq = msg.motor_state()[group.distal_slot].dq();

            static AnkleKinematicsSolver solver; //solve process
            AnkleMotorInput in{};
            in.left = group.left;
            if (in.left) {
              in.proximal = -proximal_q;
              in.distal = -distal_q;
            }else{
              // in.proximal = -proximal_q;
              // in.distal = -distal_q;
              in.proximal = proximal_q;
              in.distal = distal_q;
            }

            AnkleJointOutput out{};
            if (solver.Solve(SolveMode::kNumeric, in, &out)) {

              //todo: check left right
              float ankle_pitch = out.pitch;
              float ankle_roll = out.roll;

              if(group.left){
#ifdef PRINT_BUFFER
                buffer << "state  left motor pitch roll :" << proximal_q * rad2deg << "  "
                                                     << distal_q * rad2deg
                                                     <<std::endl;
                buffer << "state  left ankle pitch roll :" << ankle_pitch * rad2deg << "  "
                                                    << ankle_roll * rad2deg
                                                    << std::endl;
#endif
              }else{
                ankle_pitch*=-1;
                ankle_roll*=-1;
#ifdef PRINT_BUFFER
                buffer << "state  right motor pitch roll :" << proximal_q*rad2deg << "  "
                                                      << distal_q * rad2deg
                                                      << std::endl;
                buffer << "state  right ankle pitch roll :" << ankle_pitch * rad2deg << "  "
                                                    << ankle_roll * rad2deg
                                                    << std::endl;
#endif
              }

              msg.motor_state()[group.pitch_slot].q() = ankle_pitch;
              msg.motor_state()[group.roll_slot].q() = ankle_roll;

              // msg.motor_state()[group.pitch_slot].dq() = proximal_dq;
              // msg.motor_state()[group.roll_slot].dq() = distal_dq;

              // TODO  dq
            }
          };

          handle_motor(left);
          handle_motor(right);
        } else {
            int ankleleft_pitch = 4;
            int ankleleft_roll = 5;
            int ankleright_pitch = 10;
            int ankleright_roll = 11;

            float cmd4 = msg.motor_state()[ankleleft_pitch].q();
            float cmd5 = msg.motor_state()[ankleleft_roll].q();
            float cmd10 = msg.motor_state()[ankleright_pitch].q();
            float cmd11 = msg.motor_state()[ankleright_roll].q();
#ifdef PRINT_BUFFER
            buffer << "motor pitch roll :" << cmd4 * rad2deg << "  "
                                            << cmd5 * rad2deg << "  "
                                            << cmd10 * rad2deg << "  "
                                            << cmd11 * rad2deg << "  "
                                            <<std::endl;
#endif
        }

      auto &states = msg.motor_state();
      for (int slot = 0; slot < kSlotCount; ++slot) {
        if (slot == left.pitch_slot ||
            slot == left.roll_slot ||
            slot == right.pitch_slot ||
            slot == right.roll_slot) {
          continue;
        }
        const auto map = shared_->GetMotorOutputMap(slot);
        auto &slot_state = states[slot];
        slot_state.q((slot_state.q() - map.offset) / map.scale);
        slot_state.dq(slot_state.dq() / map.scale); // 注意速度不需要减 offset, 但也需要将电机输出转为 urdf 方向的输出
      }

      // 并联关节解算（PR 模式下使用）：根据主状态计算并联状态，覆盖原有值。
      if (msg.mode_pr() == 0) {

        if (!pctx->init_done_) {
          pctx->init_done_ = true;

          states[left.pitch_slot].dq() = 0.0f;
          states[left.roll_slot].dq()= 0.0f;
          states[right.pitch_slot].dq() = 0.0f;
          states[right.roll_slot].dq() = 0.0f;
        } else {
          states[left.pitch_slot].dq() = (states[left.pitch_slot].q() - pctx->ankle_q_cache_[left.pitch_slot]) / t_step;
          states[left.roll_slot].dq() = (states[left.roll_slot].q() - pctx->ankle_q_cache_[left.roll_slot]) / t_step;
          states[right.pitch_slot].dq() = (states[right.pitch_slot].q() - pctx->ankle_q_cache_[right.pitch_slot]) / t_step;
          states[right.roll_slot].dq() = (states[right.roll_slot].q() - pctx->ankle_q_cache_[right.roll_slot]) / t_step;
        }

        pctx->ankle_q_cache_[left.pitch_slot] = msg.motor_state()[left.pitch_slot].q();
        pctx->ankle_q_cache_[left.roll_slot] = msg.motor_state()[left.roll_slot].q();
        pctx->ankle_q_cache_[right.pitch_slot] = msg.motor_state()[right.pitch_slot].q();
        pctx->ankle_q_cache_[right.roll_slot] = msg.motor_state()[right.roll_slot].q();

      }

      int ankleleft_pitch = 4;
      int ankleleft_roll = 5;
      int ankleright_pitch = 10;
      int ankleright_roll = 11;

      float state4 = msg.motor_state()[ankleleft_pitch].q();
      float  state5 = msg.motor_state()[ankleleft_roll].q();
      float  state10 = msg.motor_state()[ankleright_pitch].q();
      float  state11 = msg.motor_state()[ankleright_roll].q();
#ifdef PRINT_BUFFER
      buffer << "URDF pitch roll : \n left " <<  state4 * rad2deg << "  "
                                      <<  state5 * rad2deg << " \n "
                            <<  " right " <<  state10 * rad2deg << "  "
                                      << state11 * rad2deg << "  "
                                      <<std::endl;

       std::cout << buffer.str();
#endif

      // CRC32 覆盖除 crc 字段以外的所有字段。
      if ((*pctx).lowstate_->trylock())
      {
        (*pctx).lowstate_->msg_ = msg;
        (*pctx).lowstate_->unlockAndPublish();
      }
      /*
      if((*pctx).wireless_controller_->joystick) {
            (*pctx).wireless_controller_->unlockAndPublish();
      }
      */
      SleepUntil(t0 + period);
    }
  }

} // namespace lyenbot_sdk
