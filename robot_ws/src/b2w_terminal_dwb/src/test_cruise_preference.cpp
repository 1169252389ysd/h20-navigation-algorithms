#include "cruise_preference.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

#include <cassert>
#include <initializer_list>
#include <limits>

using namespace b2w_terminal_dwb;
using Pose = geometry_msgs::msg::Pose2D;
using Path = nav_2d_msgs::msg::Path2D;
using Trajectory = dwb_msgs::msg::Trajectory2D;

Pose pose(double x, double y = 0., double heading = 0.)
{
  Pose result;
  result.x = x;
  result.y = y;
  result.theta = heading;
  return result;
}

Trajectory trajectory(std::initializer_list<Pose> poses)
{
  Trajectory result;
  result.poses = poses;
  result.velocity.x = .05;
  return result;
}

Path path(std::initializer_list<Pose> poses)
{
  Path result;
  result.poses = poses;
  return result;
}

void checkScoresAndSpeed()
{
  assert(withinCruiseScore(27.20, 27.17));
  assert(withinCruiseScore(10.50, 10.));
  assert(!withinCruiseScore(10.501, 10.));
  assert(!withinCruiseScore(-1., 10.));
  assert(!withinCruiseScore(0., -1.));
  assert(!withinCruiseScore(std::numeric_limits<double>::quiet_NaN(), 10.));
  assert(!withinCruiseScore(10., std::numeric_limits<double>::infinity()));

  nav_2d_msgs::msg::Twist2D velocity;
  velocity.x = .05;
  velocity.theta = -.05;
  assert(isCruiseAlternative(velocity));
  velocity.theta = .05;
  assert(isCruiseAlternative(velocity));
  velocity.x = .10;
  assert(!isCruiseAlternative(velocity));
  assert(isCruiseAlternative(velocity, .10));
  assert(!isCruiseAlternative(velocity, .09));
  velocity.x = .05;
  assert(isCruiseAlternative(velocity, .10));
  velocity.x = 0.;
  assert(!isCruiseAlternative(velocity));
  velocity.x = -.05;
  assert(!isCruiseAlternative(velocity));
  velocity.x = .05;
  velocity.y = .05;
  assert(!isCruiseAlternative(velocity));
  velocity.y = 0.;
  velocity.theta = std::numeric_limits<double>::quiet_NaN();
  assert(!isCruiseAlternative(velocity));
}

void checkProgress()
{
  const auto straight = path({pose(0.), pose(0.), pose(.4), pose(1.)});
  assert(advancesAlongPlan(trajectory({pose(.05), pose(.16)}), straight));
  assert(advancesAlongPlan(trajectory({pose(.05), pose(.15)}), straight));
  assert(!advancesAlongPlan(trajectory({pose(.05), pose(.149)}), straight));
  assert(!advancesAlongPlan(trajectory({pose(.3), pose(.15)}), straight));
  assert(!advancesAlongPlan(trajectory({pose(.05), pose(.05, .16)}), straight));
  assert(!advancesAlongPlan(trajectory({pose(.05), pose(.05, 0., .15)}), straight));
  assert(!advancesAlongPlan(trajectory({}), straight));
  assert(!advancesAlongPlan(trajectory({pose(.05), pose(.16)}), path({pose(0.)})));

  // The two sides of a hairpin are close in XY but far apart along the route.
  // Crossing from one side to the other does not advance around the bend.
  const auto hairpin = path({pose(0., 0.), pose(.5, 0.), pose(.5, .04), pose(0., .04)});
  assert(!advancesAlongPlan(trajectory({pose(.04, .015), pose(.04, .035)}), hairpin));

  const auto bent = path({pose(0.), pose(.5), pose(.5, .4), pose(.5, 1.)});
  assert(advancesAlongPlan(trajectory({pose(.5, .05), pose(.5, .20)}), bent));
}

void checkPathArcCurvature()
{
  const auto straight = path({pose(-2.), pose(0.), pose(0.), pose(2.)});
  assert(cruiseArcCurvature(pose(1.), straight).value() == 0.);
  constexpr double angle = 0.2;
  // A rotated robot on a rotated path gives the same body-frame result.
  const auto diagonal = path({pose(0.), pose(std::cos(angle), std::sin(angle))});
  assert(std::abs(cruiseArcCurvature(pose(0.), diagonal).value() - 4.*std::sin(angle)) < 1e-9);
  assert(std::abs(cruiseArcCurvature(pose(0., 0., angle), diagonal).value()) < 1e-9);
  const double curvature = cruiseArcCurvature(pose(0.), diagonal).value();
  nav_2d_msgs::msg::Twist2D arc;
  for (const double speed : {.05, .10}) {
    arc.x = speed;
    arc.theta = speed * curvature;
    assert(arcYawError(arc, curvature) < 1e-9);
  }
  arc.theta = 0.;
  assert(arcYawError(arc, curvature) > kCruiseArcYawTolerance);
  const auto corner = path({pose(-2.), pose(.3), pose(.3, -.4)});
  // From x=-0.1, advance 0.4 on the first segment and 0.1 on the next.
  assert(std::abs(cruiseArcCurvature(pose(-.1), corner).value() + .2/.17) < 1e-9);
  assert(!cruiseArcCurvature(pose(0.), path({pose(0.), pose(0.)})));
  assert(!cruiseArcCurvature(pose(0.), path({pose(0.), pose(.19)})));
  assert(!cruiseArcCurvature(pose(0.), path({pose(0.), pose(.3,.3)})));
  assert(!cruiseArcCurvature(pose(0.), path({pose(0.), pose(-.5)})));
  assert(!cruiseArcCurvature(pose(0.), path({pose(0.), pose(std::numeric_limits<double>::quiet_NaN())})));
  assert(cruiseArcCurvature(pose(0.), path({pose(0.), pose(.3)})).value() == 0.);
}

void checkClearance()
{
  nav2_costmap_2d::Costmap2D grid(240, 240, .025, -3., -3., nav2_costmap_2d::FREE_SPACE);
  // The live local costmap already applies 10 cm padding to the body.
  const auto clear = [&](const Trajectory & rollout) {
    return hasCruiseClearance(grid, .649, .375, rollout);
  };
  const auto mark = [&](double x, double y, unsigned char cost) {
    unsigned int mx, my;
    assert(grid.worldToMap(x, y, mx, my));
    grid.setCost(mx, my, cost);
  };
  const auto slow = trajectory({pose(0.), pose(.16)});
  const auto fast = trajectory({pose(0.), pose(.33)});
  mark(1.10, 0., nav2_costmap_2d::LETHAL_OBSTACLE);
  assert(clear(slow));
  assert(!clear(fast));
  mark(1.10, 0., nav2_costmap_2d::FREE_SPACE);
  assert(!clear(trajectory({})));
  assert(clear(slow));
  mark(.05, .50, nav2_costmap_2d::LETHAL_OBSTACLE);
  // A new observation is outside the padded body but within its extra clearance.
  assert(!clear(slow));
  mark(.05, .50, nav2_costmap_2d::NO_INFORMATION);
  assert(!clear(slow));
  mark(.05, .50, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  assert(clear(slow));
  mark(.05, .50, nav2_costmap_2d::FREE_SPACE);
  mark(.05, .73, nav2_costmap_2d::LETHAL_OBSTACLE);
  assert(clear(slow));
  constexpr double quarter_turn = 1.5707963267948966;
  assert(!clear(trajectory({pose(0., 0., quarter_turn), pose(0., .16, quarter_turn)})));
  assert(!clear(trajectory({pose(2.05), pose(2.20)})));

  // The interior of a swept segment matters even if both end poses are clear.
  mark(0., 0., nav2_costmap_2d::LETHAL_OBSTACLE);
  assert(!clear(trajectory({pose(-1.2), pose(1.2)})));
}

int main()
{
  checkScoresAndSpeed();
  checkPathArcCurvature();
  checkProgress();
  checkClearance();
}
