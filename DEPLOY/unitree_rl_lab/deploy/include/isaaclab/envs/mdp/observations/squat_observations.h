
#pragma once

#include "isaaclab/envs/manager_based_rl_env.h"
#include <math.h>
#include <cmath>
#include <chrono>

namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(squat_commands)
{
    auto & asset = env->robot;
    float squat_command_phase = asset->data.squat_command_phase;
    float pos_phase = asset->data.pos_phase;
    float phase_vel = asset->data.phase_vel;

    float pos_phase_new = pos_phase + phase_vel * env->step_dt;
    if (phase_vel > 0) {
        if (pos_phase_new > squat_command_phase)
            pos_phase_new = squat_command_phase;
    } else {
        if (pos_phase_new < squat_command_phase)
            pos_phase_new = squat_command_phase;
    }
    asset->data.pos_phase = pos_phase_new;

    std::vector<float> obs(7);
    obs[0] = squat_command_phase / M_PI;
    obs[1] = pos_phase_new / M_PI;

    obs[2] = cos(squat_command_phase);
    obs[3] = cos(pos_phase_new);

    obs[4] = sin(squat_command_phase);
    obs[5] = sin(pos_phase_new);

    obs[6] = phase_vel;

#if 0
    // auto now = std::chrono::system_clock::now();

    // // 将时间点转换为自纪元以来的时间，以微秒为单位
    // auto duration_since_epoch = now.time_since_epoch();
    // auto microseconds_since_epoch = std::chrono::duration_cast<std::chrono::microseconds>(duration_since_epoch);

    // if (squat_command_phase == pos_phase_new) {
        std::cout << "  phase  " << pos_phase  << std::endl;
        std::cout << "ang_vel: " << env->robot->data.root_ang_vel_b.transpose() << std::endl <<
                    "gravity_b: " << env->robot->data.projected_gravity_b.transpose() << std::endl <<
                    "quat_w: " << env->robot->data.root_quat_w.coeffs().transpose() << std::endl;
    // }
#endif

    return obs;
}

}
}
