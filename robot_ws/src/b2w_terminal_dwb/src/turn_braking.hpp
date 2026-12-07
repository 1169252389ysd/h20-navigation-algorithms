#pragma once
#include <algorithm>
#include <cmath>
namespace b2w_terminal_dwb {
// Candidate braking envelope, not an identified hardware deceleration model.
// Reserve 0.2 s response delay and 0.5 rad/s^2 body deceleration.
inline double brakeTurn(double requested,double error,double measured,double tolerance) {
  if (requested==0.) return 0.;
  const double direction=std::copysign(1.,error);
  const double remaining=std::max(0.,std::abs(error)-tolerance);
  if (remaining==0. || requested*direction<=0.) return 0.;
  constexpr double delay=.2,decel=.5;
  const double rate=std::max(0.,direction*measured);
  if (rate*delay+rate*rate/(2.*decel)>=remaining) return 0.;
  const double allowed=std::sqrt(decel*decel*delay*delay+2.*decel*remaining)-decel*delay;
  return direction*std::min(std::abs(requested),allowed);
}
}
