#pragma once
#include <algorithm>
#include <cmath>
namespace b2w_control_bridge {
inline float yawStep(float current,float target,double accel,double decel,double dt) {
  // On reversal, release the existing input to zero before building the other way.
  if (current*target<0.F) target=0.F;
  const double limit=(std::abs(target)<std::abs(current) ? decel : accel)*dt;
  return static_cast<float>(current+std::clamp(static_cast<double>(target-current),-limit,limit));
}
}
