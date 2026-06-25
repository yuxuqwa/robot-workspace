// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once
// #include <iomanip>  
// #include <iostream>
// #include "isaaclab/envs/manager_based_rl_env.h"

#include <iomanip>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <cstdlib>

namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(base_ang_vel)
{
    auto & asset = env->robot;
    auto & data = asset->data.root_ang_vel_b;
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(projected_gravity)
{
    auto & asset = env->robot;
    auto & data = asset->data.projected_gravity_b;
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(joint_pos)
{
    auto & asset = env->robot;
    std::vector<float> data;

    std::vector<int> joint_ids;
    try {
        joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();
    } catch(const std::exception& e) {
    }

    if(joint_ids.empty())
    {
        data.resize(asset->data.joint_pos.size());
        for(size_t i = 0; i < asset->data.joint_pos.size(); ++i)
        {
            data[i] = asset->data.joint_pos[i];
        }
    }
    else
    {
        data.resize(joint_ids.size());
        for(size_t i = 0; i < joint_ids.size(); ++i)
        {
            data[i] = asset->data.joint_pos[joint_ids[i]];
        }
    }

    return data;
}

REGISTER_OBSERVATION(joint_pos_rel)
{
    auto & asset = env->robot;
    std::vector<float> data;

    data.resize(asset->data.joint_pos.size());
    for(size_t i = 0; i < asset->data.joint_pos.size(); ++i) {
        data[i] = asset->data.joint_pos[i] - asset->data.default_joint_pos[i];
    }

    try {
        std::vector<int> joint_ids;
        joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();
        if(!joint_ids.empty()) {
            std::vector<float> tmp_data;
            tmp_data.resize(joint_ids.size());
            for(size_t i = 0; i < joint_ids.size(); ++i){
                tmp_data[i] = data[joint_ids[i]];
            }
            data = tmp_data;
        }
    } catch(const std::exception& e) {

    }

    return data;
}

REGISTER_OBSERVATION(joint_vel_rel)
{
    auto & asset = env->robot;
    auto data = asset->data.joint_vel;

    try {
        const std::vector<int> joint_ids = params["asset_cfg"]["joint_ids"].as<std::vector<int>>();

        if(!joint_ids.empty()) {
            data.resize(joint_ids.size());
            for(size_t i = 0; i < joint_ids.size(); ++i) {
                data[i] = asset->data.joint_vel[joint_ids[i]];
            }
        }
    } catch(const std::exception& e) {
    }
    return std::vector<float>(data.data(), data.data() + data.size());
}

REGISTER_OBSERVATION(last_action)
{
    auto data = env->action_manager->action();
    return std::vector<float>(data.data(), data.data() + data.size());
};

REGISTER_OBSERVATION(velocity_commands)
{
    std::vector<float> obs(3);
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    float y=joystick->ly()/1;
    float x=(-joystick->lx()/1);
    float w=(-joystick->rx()/1);

    if (y<0){ obs[0]= (-y) * cfg["lin_vel_x"][0].as<float>();}  
    else{ obs[0]= y * cfg["lin_vel_x"][1].as<float>();}

    if (x<0){ obs[1]= (-x) * cfg["lin_vel_y"][0].as<float>();}  
    else{ obs[1]= x * cfg["lin_vel_y"][1].as<float>();}

    if (w<0){ obs[2]=(-w) * cfg["ang_vel_z"][0].as<float>();}
    else{ obs[2]= w * cfg["ang_vel_z"][1].as<float>();}

    // obs[0] = std::clamp(joystick->ly(), cfg["lin_vel_x"][0].as<float>(), cfg["lin_vel_x"][1].as<float>());
    // obs[1] = std::clamp(-joystick->lx(), cfg["lin_vel_y"][0].as<float>(), cfg["lin_vel_y"][1].as<float>());
    // obs[2] = std::clamp(-joystick->rx(), cfg["ang_vel_z"][0].as<float>(), cfg["ang_vel_z"][1].as<float>());

    // std::cout << "velocity: " << obs[0] << " " << obs[1]  << " " << obs[2] << std::endl;
    // 你的输出代码（保留原有输出逻辑，仅添加格式控制）
    std::cout << "velocity: "
            << std::fixed << std::setprecision(2)  // 关键：固定2位小数
            << joystick->ly() << "  " 
            << -joystick->lx()<< "  " 
            << -joystick->rx()<< "  " 
            << obs[0] << "  " 
            << obs[1] << "  " 
            << obs[2] 
            << std::endl;

    return obs;
}

REGISTER_OBSERVATION(command_lin_vel)
{
    std::vector<float> obs(2);
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    obs[0] = std::clamp(joystick->ly(), cfg["lin_vel_x"][0].as<float>(), cfg["lin_vel_x"][1].as<float>());
    obs[1] = std::clamp(-joystick->lx(), cfg["lin_vel_y"][0].as<float>(), cfg["lin_vel_y"][1].as<float>());
    return obs;
}

REGISTER_OBSERVATION(command_ang_vel)
{
    std::vector<float> obs(1);
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    obs[0] = std::clamp(-joystick->rx(), cfg["ang_vel_z"][0].as<float>(), cfg["ang_vel_z"][1].as<float>());
    return obs;
}

REGISTER_OBSERVATION(gait_phase)
{
    float period = params["period"].as<float>();
    float delta_phase = env->step_dt * (1.0f / period);

    env->global_phase += delta_phase;
    env->global_phase = std::fmod(env->global_phase, 1.0f);

    std::vector<float> obs(2);
    obs[0] = std::sin(env->global_phase * 2 * M_PI);
    obs[1] = std::cos(env->global_phase * 2 * M_PI);
    return obs;
}

REGISTER_OBSERVATION(gait_phase_support_stand)
{

    float period = params["period"].as<float>();
    float delta_phase = env->step_dt * (1.0f / period);

    env->global_phase += delta_phase;
    env->global_phase = std::fmod(env->global_phase, 1.0f);

    //
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    float x = std::clamp(joystick->ly(), cfg["lin_vel_x"][0].as<float>(), cfg["lin_vel_x"][1].as<float>());
    float y = std::clamp(-joystick->lx(), cfg["lin_vel_y"][0].as<float>(), cfg["lin_vel_y"][1].as<float>());
    float z = std::clamp(-joystick->rx(), cfg["ang_vel_z"][0].as<float>(), cfg["ang_vel_z"][1].as<float>());

    bool zero_flag = (abs(x) + abs(y) + abs(z)) < 0.01;

    std::vector<float> obs(2);
    if (zero_flag) {
        obs[0] = 0;
        obs[1] = 0;
    } else {
        obs[0] = std::sin(env->global_phase * 2 * M_PI);
        obs[1] = std::cos(env->global_phase * 2 * M_PI);
    }

    return obs;
}


REGISTER_OBSERVATION(velocity_phase)
{
    auto & joystick = env->robot->data.joystick;

    const auto cfg = env->cfg["commands"]["base_phase"];

    float period = cfg["period"].as<float>();
    float base_offset0 = cfg["offset"][0].as<float>();
    float base_offset1 = cfg["offset"][1].as<float>();
    float threshold = cfg["threshold"].as<float>();

    bool velocity_flag =
        (std::abs(joystick->ly()) + std::abs(joystick->lx()) + std::abs(joystick->rx())) > 0.01f;


    static bool was_walking = false;
    static float current_offset0 = 0.0f;
    static float current_offset1 = 0.5f;
    static bool rng_initialized = false;

    if (!rng_initialized) {
        current_offset0 = base_offset0;
        current_offset1 = base_offset1;
        rng_initialized = true;
    }

    bool start_walking = velocity_flag && (!was_walking);

    if (start_walking) {
        env->episode_length = 0;

        bool swap_feet = (std::rand() % 2) == 1;

        if (!swap_feet) {
            current_offset0 = base_offset0;
            current_offset1 = base_offset1;
        } else {
            current_offset0 = base_offset1;
            current_offset1 = base_offset0;
        }
    }

    float phase0 = 0.0f;
    float phase1 = 0.0f;
    float swing_phase0 = 0.0f;
    float swing_phase1 = 0.0f;

    if (!velocity_flag) {
        env->episode_length = 0;
        was_walking = false;

        phase0 = 0.0f;
        phase1 = 0.0f;
        swing_phase0 = 0.0f;
        swing_phase1 = 0.0f;
    } else {
        was_walking = true;

        float global_phase =
            std::fmod((env->episode_length * env->step_dt) / period, 1.0f);

        phase0 = std::fmod(global_phase + current_offset0, 1.0f);
        phase1 = std::fmod(global_phase + current_offset1, 1.0f);

        swing_phase0 = std::max(phase0 - threshold, 0.0f) / (1.0f - threshold);
        swing_phase1 = std::max(phase1 - threshold, 0.0f) / (1.0f - threshold);
    }

    std::vector<float> obs(8);

    obs[0] = std::sin(phase0 * M_PI * 2.0f);
    obs[1] = std::sin(phase1 * M_PI * 2.0f);

    obs[2] = std::cos(phase0 * M_PI * 2.0f);
    obs[3] = std::cos(phase1 * M_PI * 2.0f);

    obs[4] = std::sin(swing_phase0 * M_PI);
    obs[5] = std::sin(swing_phase1 * M_PI);

    obs[6] = std::cos(swing_phase0 * M_PI);
    obs[7] = std::cos(swing_phase1 * M_PI);


    // std::vector<float> obs(8);
    // if (!velocity_flag) {
    //     obs[0] = 0;
    //     obs[1] = 0;

    //     obs[2] = 0;
    //     obs[3] = 0;

    //     obs[4] = 0;
    //     obs[5] = 0;
    //     obs[6] = 0;
    //     obs[7] = 0;

    // } else {
    //     obs[0] = std::sin(phase0 * M_PI * 2.0);
    //     obs[1] = std::sin(phase1 * M_PI * 2.0);

    //     obs[2] = std::cos(phase0 * M_PI * 2.0);
    //     obs[3] = std::cos(phase1 * M_PI * 2.0);

    //     obs[4] = std::sin(swing_phase0 * M_PI);
    //     obs[5] = std::sin(swing_phase1 * M_PI);
    //     obs[6] = std::cos(swing_phase0 * M_PI);
    //     obs[7] = std::cos(swing_phase1 * M_PI);
    // }


    return obs;
}

}
}
