#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "turn_braking.hpp"
#include "motion_envelope.hpp"

namespace b2w_terminal_dwb {
struct StartTurn {
  bool hold_translation;
  double angular_velocity;
  double remaining_arc;
};

class StartHeading {
 public:
  bool finished() const { return phase_ == Phase::following; }

  StartTurn update(double error, double speed, double yaw_speed, double now) {
    if (!std::isfinite(error) || !std::isfinite(speed) ||
        !std::isfinite(yaw_speed) || !std::isfinite(now)) {
      throw std::invalid_argument("Nonfinite start heading feedback");
    }
    if (phase_ == Phase::pending) {
      if (std::abs(error) <= kWaypointHeadingTolerance+1e-12) {
        phase_ = Phase::settling;
      } else {
        phase_ = Phase::stopping;
        direction_ = std::copysign(1., error);
      }
    }
    if (finished()) return {false, 0., 0.};
    if (phase_ == Phase::stopping) {
      if (!settled(speed, yaw_speed, now, .4)) return {true, 0., 0.};
      phase_ = Phase::turning;
      still_since_ = -1.;
    }
    // A small yaw fluctuation near 180 degrees must not reverse the command.
    if (std::abs(error) > pi - 5.*pi/180. && direction_*error < 0.) {
      error += direction_*2.*pi;
    }
    if (std::abs(error) <= kWaypointHeadingStop+1e-12) phase_ = Phase::settling;
    if (phase_ == Phase::settling) {
      if (std::abs(error) <= kWaypointHeadingTolerance+1e-12) {
        if (!settled(speed, yaw_speed, now, .5)) return {true, 0., 0.};
        phase_ = Phase::following;
        return {false, 0., 0.};
      }
      // Recheck the robot has stopped before correcting a rebound.
      phase_ = Phase::stopping;
      still_since_ = -1.;
      direction_ = std::copysign(1., error);
      return {true, 0., 0.};
    }
    still_since_ = -1.;
    direction_ = std::copysign(1., error);
    // Match terminal turn braking and leave a small margin inside the stop band.
    const double target_band = kWaypointHeadingStop - .02;
    return {true, brakeTurn(std::clamp(.8*error, -kYawMax, kYawMax),
                            error, yaw_speed, target_band),
            error - direction_*target_band};
  }

 private:
  bool settled(double speed, double yaw_speed, double now, double duration) {
    if (speed > .015 || std::abs(yaw_speed) > .03) {
      still_since_ = -1.;
      return false;
    }
    if (still_since_ < 0.) still_since_ = now;
    return now - still_since_ >= duration;
  }
  static constexpr double pi = 3.14159265358979323846;
  enum class Phase { pending, stopping, turning, settling, following };
  Phase phase_ = Phase::pending;
  double still_since_ = -1., direction_ = 0.;
};
}
