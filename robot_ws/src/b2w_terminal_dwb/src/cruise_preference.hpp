#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "dwb_msgs/msg/trajectory2_d.hpp"
#include "nav_2d_msgs/msg/path2_d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace b2w_terminal_dwb {

constexpr double kCruiseScoreMargin = 0.5;
constexpr double kCruiseClearance = 0.20;
constexpr double kCruiseProgress = 0.10;
constexpr double kPreferredForwardSpeed = 0.05;
constexpr double kMaxCorridorForwardSpeed = 0.10;
constexpr double kCruiseArcYawTolerance = .05 + 1e-7;

// Project the current body pose onto the local reference path, then find the
// curvature of the arc through a point 0.50 m farther along it (omega = v * curvature).
inline std::optional<double> cruiseArcCurvature(const geometry_msgs::msg::Pose2D & pose,
                                              const nav_2d_msgs::msg::Path2D & path) {
  if (path.poses.size() < 2 || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.theta)) return std::nullopt;
  double nearest = std::numeric_limits<double>::infinity();
  double fraction = 0.;
  size_t closest_segment = 0;
  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & a = path.poses[i];
    const auto & b = path.poses[i+1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length_sq = dx*dx + dy*dy;
    if (!std::isfinite(length_sq)) return std::nullopt;
    if (length_sq < 1e-16) continue;
    const double u = std::clamp(((pose.x-a.x)*dx + (pose.y-a.y)*dy)/length_sq, 0., 1.);
    const double distance = std::hypot(a.x + u*dx - pose.x, a.y + u*dy - pose.y);
    if (distance < nearest) {
      nearest = distance;
      closest_segment = i;
      fraction = u;
    }
  }
  if (!std::isfinite(nearest)) return std::nullopt;

  double remaining = .50;
  auto target = path.poses.back();
  for (size_t i = closest_segment; i + 1 < path.poses.size(); ++i) {
    const auto & a = path.poses[i];
    const auto & b = path.poses[i+1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-8) continue;
    const double start = i == closest_segment ? fraction : 0.;
    const double available = (1.-start)*length;
    if (remaining <= available) {
      const double u = start + remaining/length;
      target.x = a.x + u*dx;
      target.y = a.y + u*dy;
      break;
    }
    remaining -= available;
  }
  const double dx = target.x - pose.x, dy = target.y - pose.y;
  const double chord_sq = dx*dx + dy*dy;
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const double forward = dx*c + dy*s, left = -dx*s + dy*c;
  if (chord_sq < .04 || std::abs(std::atan2(left, forward)) > .5236) return std::nullopt;
  return 2.*left/chord_sq;
}

inline double arcYawError(const nav_2d_msgs::msg::Twist2D & velocity, double curvature) {
  return std::abs(velocity.theta - velocity.x * curvature);
}

inline bool isCruiseAlternative(const nav_2d_msgs::msg::Twist2D & velocity,
                                double speed_cap = kPreferredForwardSpeed) {
  return velocity.x >= kPreferredForwardSpeed - 1e-6 && velocity.x <= speed_cap + 1e-6 &&
         std::abs(velocity.y) < 1e-6 && std::isfinite(velocity.theta);
}

inline bool withinCruiseScore(double candidate, double nominal) {
  return std::isfinite(candidate) && std::isfinite(nominal) && nominal >= 0. &&
         candidate >= 0. && candidate <= nominal + kCruiseScoreMargin;
}

inline bool advancesAlongPlan(const dwb_msgs::msg::Trajectory2D & traj,
                              const nav_2d_msgs::msg::Path2D & plan) {
  if (traj.poses.size() < 2 || plan.poses.size() < 2) return false;
  const auto & start = traj.poses.front();
  const auto & end = traj.poses.back();
  double start_distance = std::numeric_limits<double>::infinity();
  double end_distance = start_distance;
  double start_arc = 0., end_arc = 0., arc = 0.;
  for (size_t i = 1; i < plan.poses.size(); ++i) {
    const auto & p = plan.poses[i-1];
    const double dx = plan.poses[i].x - p.x, dy = plan.poses[i].y - p.y;
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length)) return false;
    if (length < 1e-9) continue;
    const auto project = [&](const auto & point, double & best, double & along) {
      const double x = point.x - p.x, y = point.y - p.y;
      const double u = std::clamp((x*dx + y*dy)/(length*length), 0., 1.);
      const double distance = std::hypot(x - u*dx, y - u*dy);
      if (distance < best) {
        best = distance;
        along = arc + u*length;
      }
    };
    project(start, start_distance, start_arc);
    project(end, end_distance, end_arc);
    arc += length;
  }
  double travel = 0.;
  for (size_t i = 1; i < traj.poses.size(); ++i) {
    travel += std::hypot(traj.poses[i].x - traj.poses[i-1].x,
                         traj.poses[i].y - traj.poses[i-1].y);
  }
  const double progress = end_arc - start_arc;
  // A projection onto the far branch of a crossing or hairpin is not progress.
  return travel + 1e-9 >= kCruiseProgress && progress + 1e-9 >= kCruiseProgress &&
         progress <= travel + .025;
}

inline bool hasCruiseClearance(const nav2_costmap_2d::Costmap2D & map,
                               double padded_half_length, double padded_half_width,
                               const dwb_msgs::msg::Trajectory2D & traj) {
  if (traj.poses.empty() || !(padded_half_length >= .549-1e-5) ||
      !(padded_half_width >= .275-1e-5)) return false;
  // Use the same 1.5 cm guard as FilledFootprint plus the extra cruise clearance.
  const double hl = padded_half_length + .015, hw = padded_half_width + .015;
  const double radius = std::hypot(hl, hw);
  const double cell_radius = map.getResolution() / std::sqrt(2.);
  const auto clear = [&](double x, double y, double yaw, double gap) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double ex = hl*std::abs(c) + hw*std::abs(s) + gap;
    const double ey = hl*std::abs(s) + hw*std::abs(c) + gap;
    unsigned int x0, y0, x1, y1;
    if (!map.worldToMap(x-ex, y-ey, x0, y0) || !map.worldToMap(x+ex, y+ey, x1, y1)) {
      return false;
    }
    for (unsigned int j=y0; j<=y1; ++j) {
      for (unsigned int i=x0; i<=x1; ++i) {
        if (map.getCost(i,j) < nav2_costmap_2d::LETHAL_OBSTACLE) continue;
        double wx, wy;
        map.mapToWorld(i,j,wx,wy);
        const double dx=wx-x, dy=wy-y;
        const double u=std::max(0.,std::abs(dx*c+dy*s)-hl);
        const double v=std::max(0.,std::abs(dy*c-dx*s)-hw);
        if (std::hypot(u,v) < gap + cell_radius) return false;
      }
    }
    return true;
  };
  const auto & start = traj.poses.front();
  if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.theta)) return false;
  if (traj.poses.size()==1) return clear(start.x,start.y,start.theta,kCruiseClearance);
  for (size_t i=1; i<traj.poses.size(); ++i) {
    const auto & p = traj.poses[i-1];
    const auto & q = traj.poses[i];
    const double dx = q.x-p.x, dy = q.y-p.y, length = std::hypot(dx,dy);
    const double da = std::atan2(std::sin(q.theta-p.theta),std::cos(q.theta-p.theta));
    if (!std::isfinite(length) || !std::isfinite(da)) return false;
    const int steps = std::max({1,static_cast<int>(std::ceil(length/.025)),
                                static_cast<int>(std::ceil(std::abs(da)/.025))});
    // Cover the motion between samples and the sagitta of the generator's arc.
    const double chord_error = .5*length*std::tan(std::abs(da)/4.);
    const double gap = kCruiseClearance + chord_error + .5*(length+radius*std::abs(da))/steps;
    for (int j=0; j<=steps; ++j) {
      const double u = static_cast<double>(j)/steps;
      if (!clear(p.x+u*dx,p.y+u*dy,p.theta+u*da,gap)) return false;
    }
  }
  return true;
}

inline bool hasCruiseClearance(nav2_costmap_2d::Costmap2DROS & ros,
                               const dwb_msgs::msg::Trajectory2D & traj) {
  double hl=0., hw=0.;
  for (const auto & p : ros.getRobotFootprint()) {
    hl=std::max(hl,std::abs(p.x));
    hw=std::max(hw,std::abs(p.y));
  }
  return hasCruiseClearance(*ros.getCostmap(),hl,hw,traj);
}

}
