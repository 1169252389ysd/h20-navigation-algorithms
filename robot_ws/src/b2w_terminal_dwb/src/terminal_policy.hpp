#pragma once
#include "turn_braking.hpp"
#include "motion_envelope.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>

namespace b2w_terminal_dwb {
struct TerminalResult { bool active; double wz; std::string error; };
// This latch separates goal-heading control from chasing a nearby XY point.
// Position is accepted once; subsequent yaw alignment does not recheck distance.
class TerminalPolicy {
 public:
  void waypointMode(bool enabled) { waypoint_=enabled; reset(); }
  bool positionOnly() const { return waypoint_; }
  double positionTolerance() const { return waypoint_ ? waypoint_radius_ : .03; }
  void setWaypointRadius(double radius) {
    if (!std::isfinite(radius) || radius <= 0.) throw std::invalid_argument("Invalid waypoint XY tolerance");
    waypoint_radius_=radius;
  }
  double headingTolerance() const { return waypoint_ ? std::acos(-1.) : .1; }
  bool ready() const { return ready_; }
  bool completed() const { return completed_; }
  void markCompleted() { completed_=true; }
  void reset() { ready_=completed_=false; active_=false; initial_stop_done_=false; heading_hold_=false; entered_=last_=stopped_=settled_=-1.; }
  TerminalResult update(double distance, double yaw_error, double speed,
                        double yaw_speed, double now) {
    ready_=false;
    if (!std::isfinite(distance) || !std::isfinite(yaw_error) ||
        !std::isfinite(speed) || !std::isfinite(yaw_speed) || !std::isfinite(now) ||
        distance<0 || speed<0 || (last_>=0 && now<last_))
      return {true,0.,"invalid terminal feedback/time"};
    last_=now;
    if (waypoint_) {
      ready_ = distance <= waypoint_radius_;
      return {ready_,0.,""};
    }
    if (!active_ && distance<=positionTolerance()) { active_=true; entered_=now; }
    if (!active_) return {false,0.,""};
    if (now-entered_>90.) return {true,0.,"terminal heading deadline"};
    // Require the initial stop once. Wheel-leg turning can produce small
    // translations; re-entering this gate on every step chops the yaw command.
    // Existing footprint and overspeed checks still bound the turn.
    if (!initial_stop_done_) {
      if (speed>.015) stopped_=-1.;
      else if (stopped_<0.) stopped_=now;
      if (stopped_<0. || now-stopped_<.4) return {true,0.,""};
      initial_stop_done_=true;
    }
    // Enter stop/settle well inside the final acceptance band. Once stopped,
    // tolerate rebound inside the outer band instead of repeatedly restarting.
    const double stop_angle=3.0*3.14159265358979323846/180.;
    const double resume_angle=headingTolerance();
    const double abs_error=std::abs(yaw_error);
    if (heading_hold_ && abs_error>resume_angle+1e-12) heading_hold_=false;
    if (!heading_hold_ && abs_error<=stop_angle+1e-12) heading_hold_=true;
    if (heading_hold_) {
      if (speed>.015 || std::abs(yaw_speed)>.03) settled_=-1.;
      else if (settled_<0.) settled_=now;
      ready_=settled_>=0 && now-settled_>=.5;
      return {true,0.,""};
    }
    settled_=-1.;
    return {true,brakeTurn(std::clamp(.8*yaw_error,-kYawMax,kYawMax),yaw_error,yaw_speed,stop_angle-.02),""};
  }
 private:
  bool waypoint_=false;
  double waypoint_radius_=.20;
  bool active_=false,ready_=false,completed_=false,initial_stop_done_=false,heading_hold_=false;
  double entered_=-1.,last_=-1.,stopped_=-1.,settled_=-1.;
};
}
