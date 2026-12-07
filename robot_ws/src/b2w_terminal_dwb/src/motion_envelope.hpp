#pragma once
#include <algorithm>
namespace b2w_terminal_dwb {
constexpr double kCruiseMax = .30;
constexpr double kYawMax = .30;
constexpr double kWaypointHeadingTolerance = 10.0 * 3.14159265358979323846 / 180.;
constexpr double kWaypointHeadingStop = 8.0 * 3.14159265358979323846 / 180.;
constexpr double kApproachMax = .05;
constexpr double kApproachDistance = .60;
constexpr double kSlowdownDistance = 1.20;
inline double bodySpeedCap(double distance) {
 // Keep 3cm goal approach slow; avoid a step from .30 to .05 at 60cm.
 const double u=std::clamp((distance-kApproachDistance)/(kSlowdownDistance-kApproachDistance),0.,1.);
 return kApproachMax+u*(kCruiseMax-kApproachMax);
}
inline double rolloutHorizon(double distance) {
 // Preserve at most a 1 m forward lookahead at cruise; maintain the original
 // low-speed terminal horizon inside the final 60 cm.
 const double cap=bodySpeedCap(distance);
 return std::clamp(distance/cap,1.,1./cap);
}
}
