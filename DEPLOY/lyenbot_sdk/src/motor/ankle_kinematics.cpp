#include "lyenbot_sdk/motor/ankle_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace lyenbot_sdk {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

double NormalizeAngle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

double SelectValidAngle(double a1, double a2) {
  double n1 = NormalizeAngle(a1);
  double n2 = NormalizeAngle(a2);

  const bool v1 = (n1 >= -kPi / 2.0) && (n1 <= kPi / 2.0);
  const bool v2 = (n2 >= -kPi / 2.0) && (n2 <= kPi / 2.0);

  if (v1 && v2) {
    return (std::abs(n1) <= std::abs(n2)) ? n1 : n2;
  }
  if (v1) {
    return n1;
  }
  if (v2) {
    return n2;
  }

  double s = NormalizeAngle(n1);
  if (s > kPi / 2.0) {
    s -= kPi;
  }
  if (s < -kPi / 2.0) {
    s += kPi;
  }
  return s;
}

Vec3 RotateX(const Vec3 &p, double roll) {
  const double c = std::cos(roll);
  const double s = std::sin(roll);
  return Vec3{p.x, p.y * c - p.z * s, p.y * s + p.z * c};
}

Vec3 RotateY(const Vec3 &p, double pitch) {
  const double c = std::cos(pitch);
  const double s = std::sin(pitch);
  return Vec3{p.x * c + p.z * s, p.y, -p.x * s + p.z * c};
}

Vec3 TranslateZ(const Vec3 &p, double dz) {
  return Vec3{p.x, p.y, p.z + dz};
}

Vec3 ComputeRotatedC(double roll, double pitch, const Vec3 &c0, double l_2) {
  Vec3 p = RotateX(c0, roll);
  p = TranslateZ(p, -l_2);
  p = RotateY(p, pitch);
  p = TranslateZ(p, +l_2);
  return p;
}

void ComputeTheta(const Vec3 &c1, const Vec3 &c2,
                  const Vec3 &a1, const Vec3 &a2,
                  double l_rod1, double l_rod2, double l_bar,
                  double &theta1, double &theta2) {
  const double dy1 = c1.y - a1.y;
  const double dz1 = c1.z - a1.z;
  const double dy2 = c2.y - a2.y;
  const double dz2 = c2.z - a2.z;

  const double norm_ca1 = std::sqrt((c1.x - a1.x) * (c1.x - a1.x) +
                                    (c1.y - a1.y) * (c1.y - a1.y) +
                                    (c1.z - a1.z) * (c1.z - a1.z));
  const double norm_ca2 = std::sqrt((c2.x - a2.x) * (c2.x - a2.x) +
                                    (c2.y - a2.y) * (c2.y - a2.y) +
                                    (c2.z - a2.z) * (c2.z - a2.z));

  const double c1v = (l_rod1 * l_rod1 - l_bar * l_bar - norm_ca1 * norm_ca1) / (-2.0 * l_bar);
  const double c2v = (l_rod2 * l_rod2 - l_bar * l_bar - norm_ca2 * norm_ca2) / ( 2.0 * l_bar);

  const double denom1 = std::sqrt(dy1 * dy1 + dz1 * dz1);
  const double denom2 = std::sqrt(dy2 * dy2 + dz2 * dz2);
  if (denom1 == 0.0 || denom2 == 0.0) {
    theta1 = 0.0;
    theta2 = 0.0;
    return;
  }

  double arg1 = c1v / denom1;
  double arg2 = c2v / denom2;
  arg1 = std::max(-1.0, std::min(1.0, arg1));
  arg2 = std::max(-1.0, std::min(1.0, arg2));

  const double phi1 = std::atan2(dy1, dz1);
  const double phi2 = std::atan2(dy2, dz2);

  const double asin1 = std::asin(arg1);
  const double asin2 = std::asin(arg2);

  const double t1a = asin1 - phi1;
  const double t1b = (kPi - asin1) - phi1;
  const double t2a = asin2 - phi2;
  const double t2b = (kPi - asin2) - phi2;

  theta1 = SelectValidAngle(t1a, t1b);
  theta2 = SelectValidAngle(t2a, t2b);
}

bool SolveForwardInternal(const AnkleInput &in, AnkleMotorOutput *out) {
  if (!out) {
    return false;
  }
  const double l_axis = 0.03685;
  const double l_axis_c = 0.033;
  const double l_bar = 0.0225;
  const double l_bar_c = 0.0185;
  const double l_rod1 = in.left ? 0.2105 : 0.1455;
  const double l_rod2 = in.left ? 0.1455 : 0.2105;
  const double l_2 = 0.0;
  const double lz = 0.01;

  const Vec3 c1_0{-l_axis_c,  l_bar_c, -lz};
  const Vec3 c2_0{-l_axis_c, -l_bar_c, -lz};
  const Vec3 a1_0{-l_axis, 0.0, in.left ? 0.200 : 0.135};
  const Vec3 a2_0{-l_axis, 0.0, in.left ? 0.135 : 0.200};

  const double roll = in.roll;
  const double pitch = in.pitch;

  const Vec3 c1 = ComputeRotatedC(roll, pitch, c1_0, l_2);
  const Vec3 c2 = ComputeRotatedC(roll, pitch, c2_0, l_2);

  double theta1 = 0.0;
  double theta2 = 0.0;
  ComputeTheta(c1, c2, a1_0, a2_0, l_rod1, l_rod2, l_bar, theta1, theta2);

  if (in.left) {
    out->proximal = static_cast<float>(theta1);
    out->distal = static_cast<float>(theta2);
  } else {
    out->proximal = static_cast<float>(theta2);
    out->distal = static_cast<float>(theta1);
  }
  return true;
}

bool SolveInverseIterative(const AnkleMotorInput &in, AnkleJointOutput *out, int max_iters) {
  if (!out) {
    return false;
  }
  double pitch = 0.0;
  double roll = 0.0;
  constexpr double kTol = 1e-6;
  constexpr double kStep = 1e-4;

  for (int iter = 0; iter < max_iters; ++iter) {
    AnkleInput guess{};
    guess.left = in.left;
    guess.pitch = static_cast<float>(pitch);
    guess.roll = static_cast<float>(roll);
    AnkleMotorOutput f0{};
    if (!SolveForwardInternal(guess, &f0)) {
      return false;
    }
    const double e1 = static_cast<double>(f0.proximal) - in.proximal;
    const double e2 = static_cast<double>(f0.distal) - in.distal;
    if (std::abs(e1) < kTol && std::abs(e2) < kTol) {
      out->pitch = static_cast<float>(pitch);
      out->roll = static_cast<float>(roll);
      return true;
    }

    AnkleInput gp = guess;
    gp.pitch = static_cast<float>(pitch + kStep);
    AnkleMotorOutput fp{};
    SolveForwardInternal(gp, &fp);
    AnkleInput gr = guess;
    gr.roll = static_cast<float>(roll + kStep);
    AnkleMotorOutput fr{};
    SolveForwardInternal(gr, &fr);

    const double j11 = (fp.proximal - f0.proximal) / kStep;
    const double j12 = (fr.proximal - f0.proximal) / kStep;
    const double j21 = (fp.distal - f0.distal) / kStep;
    const double j22 = (fr.distal - f0.distal) / kStep;

    const double det = j11 * j22 - j12 * j21;
    if (std::abs(det) < 1e-9) {
      break;
    }

    const double dp = (-e1 * j22 + e2 * j12) / det;
    const double dr = (-j11 * e2 + j21 * e1) / det;

    pitch += dp;
    roll += dr;
  }
  out->pitch = static_cast<float>(pitch);
  out->roll = static_cast<float>(roll);
  return false;
}

}  // namespace

bool AnkleKinematicsSolver::Solve(SolveMode, const AnkleInput &in, AnkleMotorOutput *out) const {
  return SolveForwardInternal(in, out);
}

bool AnkleKinematicsSolver::Solve(SolveMode mode, const AnkleMotorInput &in, AnkleJointOutput *out) const {
  if (mode == SolveMode::kNumeric) {
    return SolveInverseIterative(in, out, 60);
  }
  return SolveInverseIterative(in, out, 40);
}

}  // namespace lyenbot_sdk
