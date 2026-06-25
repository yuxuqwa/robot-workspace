#ifndef LYENBOT_SDK_MOTOR_ANKLE_KINEMATICS_HPP
#define LYENBOT_SDK_MOTOR_ANKLE_KINEMATICS_HPP

#include <string>

namespace lyenbot_sdk {

enum class SolveMode {
  kAnalytic,
  kNumeric,
};

struct AnkleInput {
  bool left = false;
  float pitch = 0.0f;
  float roll = 0.0f;
};

struct AnkleMotorOutput {
  float proximal = 0.0f;  // 近心端电机角
  float distal = 0.0f;    // 远心端电机角
};

struct AnkleMotorInput {
  bool left = false;
  float proximal = 0.0f;  // 近心端电机角
  float distal = 0.0f;    // 远心端电机角
};

struct AnkleJointOutput {
  float pitch = 0.0f;
  float roll = 0.0f;
};

class AnkleKinematicsSolver {
 public:
  bool Solve(SolveMode mode, const AnkleInput &in, AnkleMotorOutput *out) const;
  bool Solve(SolveMode mode, const AnkleMotorInput &in, AnkleJointOutput *out) const;
};

}  // namespace lyenbot_sdk

#endif  // LYENBOT_SDK_MOTOR_ANKLE_KINEMATICS_HPP
