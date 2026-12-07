#pragma once
#include "nav2_core/goal_checker.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "terminal_policy.hpp"
#include <limits>
#include <stdexcept>
namespace b2w_terminal_dwb {
// A per-controller, per-goal policy owns the position latch. Nav2 resets its
// GoalChecker on every 1 Hz updated path, so the controller rebinds it each cycle.
// No global state or ROS topic can carry acceptance from another goal.
class LatchedGoalChecker : public nav2_core::GoalChecker {
 public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
      const std::string & name,
      const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {
    auto node=parent.lock();
    for (const auto & v : {std::make_pair("xy_goal_tolerance",.03),
                           std::make_pair("yaw_goal_tolerance",.1)}) {
      const auto key=name+"."+v.first;
      if (!node->has_parameter(key)) node->declare_parameter(key,v.second);
      if (std::abs(node->get_parameter(key).as_double()-v.second)>1e-9)
        throw std::runtime_error("LatchedGoalChecker requires reviewed 0.03m/0.1rad tolerances");
    }
  }
  void reset() override { policy_=nullptr; }
  void bind(TerminalPolicy * policy) { policy_=policy; }
  bool isGoalReached(const geometry_msgs::msg::Pose & pose,
      const geometry_msgs::msg::Pose & goal,const geometry_msgs::msg::Twist & speed) override {
    const double v=std::hypot(speed.linear.x,speed.linear.y),w=speed.angular.z;
    if (!std::isfinite(v) || !std::isfinite(w)) return false;
    if (policy_ && policy_->positionOnly()) {
      const double distance = std::hypot(goal.position.x-pose.position.x, goal.position.y-pose.position.y);
      if (!policy_->ready() || !std::isfinite(distance) || distance>policy_->positionTolerance()) return false;
      policy_->markCompleted();
      return true;
    }
    const double angle=tf2::getYaw(goal.orientation)-tf2::getYaw(pose.orientation);
    const double error=std::atan2(std::sin(angle),std::cos(angle));
    if (!policy_ || !policy_->ready() || !std::isfinite(error) ||
        std::abs(error)>policy_->headingTolerance()+1e-12 ||
        v>.015 || std::abs(w)>.03) return false;
    policy_->markCompleted();return true;
  }
  bool getTolerances(geometry_msgs::msg::Pose & pose,geometry_msgs::msg::Twist & speed) override {
    pose.position.x=pose.position.y=policy_ ? policy_->positionTolerance() : .03;
    pose.position.z=std::numeric_limits<double>::lowest();
    const double yaw_tolerance=policy_ ? policy_->headingTolerance() : .1;
    pose.orientation.z=std::sin(yaw_tolerance/2);pose.orientation.w=std::cos(yaw_tolerance/2);
    const bool position_only=policy_ && policy_->positionOnly();
    speed.linear.x=speed.linear.y=position_only ? std::numeric_limits<double>::lowest() : .015;
    speed.angular.z=position_only ? std::numeric_limits<double>::lowest() : .03;
    speed.linear.z=speed.angular.x=speed.angular.y=std::numeric_limits<double>::lowest();
    return true;
  }
 private:
  TerminalPolicy * policy_=nullptr; // Owned by controller; used only in its control loop.
};
}
