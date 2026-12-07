#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_2d_msgs/msg/path2_d.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace b2w_terminal_dwb {
namespace corridor_geometry {

constexpr double kEnterWidth = 2.0;
constexpr double kExitWidth = 2.2;
constexpr double kStationSpacing = .20;
constexpr double kExitSeconds = 1.0;
constexpr double kMaxWideObservationGap = .40;
constexpr double kRearExtent = .67;  // Includes the padded half-length and sweep guard.
constexpr int kRequiredNarrowSections = 3;
struct Point { double x = 0., y = 0.; };
struct Side { double distance; bool hit_wall; };

// Exact distance to the first lethal cell, unknown cell, or local-map boundary.
// Only a known lethal cell contributes positive wall evidence.
inline Side measureSide(const nav2_costmap_2d::Costmap2D & map, Point p, Point dir)
{
  unsigned int mx, my;
  if (!map.worldToMap(p.x, p.y, mx, my)) return {0., false};
  int x = static_cast<int>(mx), y = static_cast<int>(my);
  const double res = map.getResolution();
  const int sx = dir.x > 0. ? 1 : -1, sy = dir.y > 0. ? 1 : -1;
  const double inf = std::numeric_limits<double>::infinity();
  const double step_x = dir.x == 0. ? inf : res / std::abs(dir.x);
  const double step_y = dir.y == 0. ? inf : res / std::abs(dir.y);
  double next_x = dir.x == 0. ? inf :
    std::max(0., (map.getOriginX() + (x + (sx > 0)) * res - p.x) / dir.x);
  double next_y = dir.y == 0. ? inf :
    std::max(0., (map.getOriginY() + (y + (sy > 0)) * res - p.y) / dir.y);
  double distance = 0.;
  while (x >= 0 && y >= 0 && x < static_cast<int>(map.getSizeInCellsX()) &&
         y < static_cast<int>(map.getSizeInCellsY())) {
    const auto cost = map.getCost(x, y);
    if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
      return {distance, distance > 0. && cost == nav2_costmap_2d::LETHAL_OBSTACLE};
    }
    distance = std::min(next_x, next_y);
    if (distance > kExitWidth) return {kExitWidth, false};
    // Crossing a grid corner advances both coordinates.
    if (next_x <= distance) { x += sx; next_x += step_x; }
    if (next_y <= distance) { y += sy; next_y += step_y; }
  }
  return {distance, false};
}

enum class Section { Narrow, Wide, Indeterminate };

inline Section section(const nav2_costmap_2d::Costmap2D & map, Point at,
                       Point normal, double threshold)
{
  const auto left = measureSide(map, at, normal);
  const auto right = measureSide(map, at, {-normal.x, -normal.y});
  const double width = left.distance + right.distance;
  if (left.hit_wall && right.hit_wall && width <= threshold) return Section::Narrow;
  // Even when one or both rays leave the observed map, the observed spans can
  // already prove that the corridor is wider than the release threshold.
  if (width > threshold) return Section::Wide;
  return Section::Indeterminate;
}

// Nearest point on the current transformed path, then stations every 20 cm.
// The tenth point provides the forward tangent for the 1.6 m cross-section.
// Short paths are never extended or padded by repeated copies of the endpoint.
inline size_t aheadStations(const geometry_msgs::msg::Pose2D & pose,
                            const nav_2d_msgs::msg::Path2D & plan,
                            std::array<Point, 10> & out)
{
  double nearest = std::numeric_limits<double>::infinity();
  size_t segment = 0;
  for (size_t i = 1; i < plan.poses.size(); ++i) {
    const auto & a = plan.poses[i-1]; const auto & b = plan.poses[i];
    const double dx = b.x - a.x, dy = b.y - a.y, squared = dx*dx + dy*dy;
    if (!std::isfinite(squared)) return 0;
    if (squared < 1e-16) continue;
    const double u = std::clamp(((pose.x-a.x)*dx + (pose.y-a.y)*dy)/squared, 0., 1.);
    const Point p{a.x+u*dx, a.y+u*dy};
    const double distance = std::hypot(p.x-pose.x, p.y-pose.y);
    if (distance < nearest) { nearest = distance; segment = i; out[0] = p; }
  }
  if (!std::isfinite(nearest)) return 0;
  size_t count = 1;
  double accumulated = 0.;
  Point from = out[0];
  for (size_t i = segment; i < plan.poses.size() && count < out.size(); ++i) {
    const Point to{plan.poses[i].x, plan.poses[i].y};
    const double dx = to.x-from.x, dy = to.y-from.y, length = std::hypot(dx, dy);
    if (length < 1e-8) continue;
    while (count < out.size() && count*kStationSpacing <= accumulated + length) {
      const double u = (count*kStationSpacing - accumulated)/length;
      out[count++] = {from.x + u*dx, from.y + u*dy};
    }
    accumulated += length;
    from = to;
  }
  return count;
}

}  // namespace corridor_geometry

class CorridorGate {
 public:
  void reset() { active_ = false; wide_since_ = last_wide_ = -1.; }

  // Map, pose and plan are in the same frame; caller holds the costmap mutex.
  bool update(const nav2_costmap_2d::Costmap2D & map, const geometry_msgs::msg::Pose2D & pose,
              const nav_2d_msgs::msg::Path2D & plan, double now)
  {
    using namespace corridor_geometry;
    std::array<Point, 10> stations{};
    const size_t count = aheadStations(pose, plan, stations);
    const double threshold = active_ ? kExitWidth : kEnterWidth;
    int run = 0;
    bool wide = count >= 4 && std::isfinite(pose.theta);
    for (size_t i = 0; i+1 < count; ++i) {
      const auto & a = stations[i == 0 ? 0 : i-1]; const auto & b = stations[i+1];
      const double dx = b.x-a.x, dy = b.y-a.y, length = std::hypot(dx, dy);
      const auto observed = length < 1e-6 ? Section::Indeterminate :
        section(map, stations[i], {-dy/length, dx/length}, threshold);
      run = observed == Section::Narrow ? run+1 : 0;
      if (run >= kRequiredNarrowSections) {
        active_ = true;
        wide_since_ = -1.;
        return true;
      }
      wide = wide && observed == Section::Wide;
    }
    if (count >= 2 && std::isfinite(pose.theta)) {
      // A fresh plugin/goal can start with its tail still in the throat. Extend
      // two stations behind the rear edge so even its last cross-section may
      // be corroborated by a continuous pair of walls. A run wholly behind
      // the vehicle cannot qualify: any three of these six include i <= 3.
      const double c = std::cos(pose.theta), s = std::sin(pose.theta);
      run = 0;
      for (int i = 0; i < 6; ++i) {
        const double back = i*kRearExtent/3.;
        const Point p{pose.x-back*c, pose.y-back*s};
        const auto observed = section(map, p, {-s,c}, threshold);
        if (i <= 3) wide = wide && observed == Section::Wide;
        run = observed == Section::Narrow ? run+1 : 0;
        if (run >= kRequiredNarrowSections) {
          active_ = true;
          wide_since_ = -1.;
          return true;
        }
      }
    }
    if (!active_ || !wide || !std::isfinite(now)) { wide_since_ = -1.; return active_; }
    if (wide_since_ < 0. || now < last_wide_ || now-last_wide_ > kMaxWideObservationGap) {
      wide_since_ = now;
    }
    last_wide_ = now;
    if (now-wide_since_ >= kExitSeconds) reset();
    return active_;
  }

 private:
  bool active_ = false;
  double wide_since_ = -1.;
  double last_wide_ = -1.;
};
}  // namespace b2w_terminal_dwb
