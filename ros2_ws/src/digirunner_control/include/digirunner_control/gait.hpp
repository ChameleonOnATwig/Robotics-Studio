// Copyright 2026 Digi-Runner team. MIT License.
// Gait math for classical_controller. No ROS inside, so it can be unit-tested.
//
// Joint order everywhere (the same order as joint_commands and servos.yaml):
//   0 left side swing ("hip yaw"), 1 left hip pitch, 2 left calf,
//   3 right side swing,            4 right hip pitch, 5 right calf
// All angles are radians, relative to each servo's calibrated zero.

#ifndef DIGIRUNNER_CONTROL__GAIT_HPP_
#define DIGIRUNNER_CONTROL__GAIT_HPP_

#include <algorithm>
#include <array>
#include <cmath>

namespace digirunner_control
{

using Joints = std::array<double, 6>;
constexpr double kPi = 3.14159265358979323846;

// Joint-space sine gait (the walk.py formula, and the gait that walked in the PyBullet sim):
//   hip pitch = swing * sin(phase) + lift_hip  * lift
//   calf      = swing * sin(phase) + lift_calf * lift   (follows hip pitch: no ankle, so this
//                                                        keeps the calf and sole level)
//   side      = sway  * sin(2 pi f t + sway_phase)     (shifts weight over the stance foot)
//   lift      = max(0, sin(phase + lift_phase)) ^ lift_power
// The right leg runs half a cycle behind the left.
struct GaitParams
{
  double frequency = 1.0;     // Hz, one full cycle = two steps
  double swing = 0.12;
  double lift_hip = 0.04;
  double lift_calf = 0.0;
  double lift_phase = 0.7;
  double lift_power = 1.0;
  double sway = 0.03;
  double sway_phase = -1.25;
};

inline Joints gait_offsets(const GaitParams & p, double t)
{
  Joints out{};
  const double w = 2 * kPi * p.frequency;
  const double side = p.sway * std::sin(w * t + p.sway_phase);
  for (int leg = 0; leg < 2; ++leg) {
    const double phase = w * t + (leg == 0 ? 0.0 : kPi);
    const double lift = std::pow(std::max(0.0, std::sin(phase + p.lift_phase)), p.lift_power);
    const double swing = p.swing * std::sin(phase);
    out[3 * leg + 0] = side;
    out[3 * leg + 1] = swing + p.lift_hip * lift;
    out[3 * leg + 2] = swing + p.lift_calf * lift;
  }
  return out;
}

// Steps completed after walking for t seconds (one step = half a cycle).
inline int steps_done(const GaitParams & p, double t)
{
  return t <= 0 ? 0 : static_cast<int>(std::floor(2 * p.frequency * t));
}

// Smooth 0 -> 1 over `duration` (cosine ease-in/out); 1 when duration <= 0.
inline double ease(double t, double duration)
{
  if (duration <= 0 || t >= duration) {return 1.0;}
  if (t <= 0) {return 0.0;}
  return 0.5 - 0.5 * std::cos(kPi * t / duration);
}

inline Joints blend(const Joints & from, const Joints & to, double s)
{
  Joints out{};
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = from[i] + (to[i] - from[i]) * s;
  }
  return out;
}

// Move `current` towards `target`, at most `max_step` rad per joint (the speed limit).
inline Joints limit_step(const Joints & current, const Joints & target, double max_step)
{
  Joints out{};
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = current[i] + std::clamp(target[i] - current[i], -max_step, max_step);
  }
  return out;
}

}  // namespace digirunner_control

#endif  // DIGIRUNNER_CONTROL__GAIT_HPP_
