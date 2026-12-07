// b2w_nav/src/b2w_control_bridge/include/b2w_control_bridge/sport_state_to_odom.hpp
#ifndef B2W_CONTROL_BRIDGE__SPORT_STATE_TO_ODOM_HPP_
#define B2W_CONTROL_BRIDGE__SPORT_STATE_TO_ODOM_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <unitree_go/msg/sport_mode_state.hpp>

namespace b2w_control_bridge
{

// /sportmodestate (unitree_go, 500 Hz, 运动板一手源) → /sport_odom
// (nav_msgs/Odometry)。用途：原厂 /dog_odom 导航副本固件故障（位置分量
// 归零，2026-10-09 三方对照定案），以健康一手源替代为 live AMCL/Nav2
// 的里程计输入。本节点只发 Odometry，不发 TF（TF 由 odom_to_tf.py 或
// LIO 链负责，避免双源冲突）。
class SportStateToOdom : public rclcpp::Node
{
public:
  SportStateToOdom();
  explicit SportStateToOdom(const rclcpp::NodeOptions & options);

private:
  void sportCallback(const unitree_go::msg::SportModeState::SharedPtr msg);

  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr sport_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  std::string frame_id_;
  std::string child_frame_id_;
  // 对角协方差（方差，非标准差），非对角恒零
  double pose_cov_xy_;
  double pose_cov_z_;
  double pose_cov_yaw_;
  double twist_cov_;

  // 实机 stamp 恒 0（2026-10-09 bag 实测）：一次性 WARN 后用到达时刻盖章
  bool zero_stamp_warned_ = false;
};

}  // namespace b2w_control_bridge

#endif  // B2W_CONTROL_BRIDGE__SPORT_STATE_TO_ODOM_HPP_
