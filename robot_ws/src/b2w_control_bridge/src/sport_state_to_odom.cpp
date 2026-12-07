// b2w_nav/src/b2w_control_bridge/src/sport_state_to_odom.cpp
#include "b2w_control_bridge/sport_state_to_odom.hpp"

namespace b2w_control_bridge
{

SportStateToOdom::SportStateToOdom()
: SportStateToOdom(rclcpp::NodeOptions())
{
}

SportStateToOdom::SportStateToOdom(const rclcpp::NodeOptions & options)
: Node("sport_state_to_odom", options)
{
  this->declare_parameter("frame_id", "odom");
  this->declare_parameter("child_frame_id", "base_link");
  // 默认值取直走段实测误差量级（10 m 卷尺: 一手源净差 0.36~0.45 m，
  // 但逐帧噪声远小于系统偏差；协方差表逐帧不确定度）
  this->declare_parameter("pose_cov_xy", 0.01);
  this->declare_parameter("pose_cov_z", 0.01);
  this->declare_parameter("pose_cov_yaw", 0.01);
  this->declare_parameter("twist_cov", 0.01);

  frame_id_ = this->get_parameter("frame_id").as_string();
  child_frame_id_ = this->get_parameter("child_frame_id").as_string();
  pose_cov_xy_ = this->get_parameter("pose_cov_xy").as_double();
  pose_cov_z_ = this->get_parameter("pose_cov_z").as_double();
  pose_cov_yaw_ = this->get_parameter("pose_cov_yaw").as_double();
  twist_cov_ = this->get_parameter("twist_cov").as_double();

  // 实测发布端 QoS（2026-10-09 bag metadata）：RELIABLE/VOLATILE/KEEP_LAST(1)；
  // 订阅端用 SensorDataQoS（BEST_EFFORT）可与之兼容且容忍丢帧
  sport_sub_ = this->create_subscription<unitree_go::msg::SportModeState>(
    "/sportmodestate", rclcpp::SensorDataQoS(),
    std::bind(&SportStateToOdom::sportCallback, this, std::placeholders::_1));

  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/sport_odom", 10);

  RCLCPP_INFO(this->get_logger(),
              "SportStateToOdom initialized: /sportmodestate -> /sport_odom (%s -> %s)",
              frame_id_.c_str(), child_frame_id_.c_str());
}

void SportStateToOdom::sportCallback(
  const unitree_go::msg::SportModeState::SharedPtr msg)
{
  nav_msgs::msg::Odometry odom;

  // 实机固件 stamp 恒 0，不可用作时间戳；一律以到达时刻盖章
  if (msg->stamp.sec == 0 && msg->stamp.nanosec == 0 && !zero_stamp_warned_) {
    zero_stamp_warned_ = true;
    RCLCPP_WARN(this->get_logger(),
                "incoming /sportmodestate stamp is 0 (firmware behavior); "
                "stamping /sport_odom with arrival time");
  }
  odom.header.stamp = this->now();
  odom.header.frame_id = frame_id_;
  odom.child_frame_id = child_frame_id_;

  odom.pose.pose.position.x = msg->position[0];
  odom.pose.pose.position.y = msg->position[1];
  odom.pose.pose.position.z = msg->position[2];

  // 宇树四元数序为 [w,x,y,z]，ROS 为 [x,y,z,w]
  odom.pose.pose.orientation.x = msg->imu_state.quaternion[1];
  odom.pose.pose.orientation.y = msg->imu_state.quaternion[2];
  odom.pose.pose.orientation.z = msg->imu_state.quaternion[3];
  odom.pose.pose.orientation.w = msg->imu_state.quaternion[0];

  // velocity 为机体系速度，与 child_frame_id 约定一致
  odom.twist.twist.linear.x = msg->velocity[0];
  odom.twist.twist.linear.y = msg->velocity[1];
  odom.twist.twist.linear.z = msg->velocity[2];
  odom.twist.twist.angular.z = msg->yaw_speed;

  // 对角协方差（6x6 行主序，序 x,y,z,roll,pitch,yaw）
  odom.pose.covariance[0] = pose_cov_xy_;
  odom.pose.covariance[7] = pose_cov_xy_;
  odom.pose.covariance[14] = pose_cov_z_;
  odom.pose.covariance[21] = pose_cov_yaw_;
  odom.pose.covariance[28] = pose_cov_yaw_;
  odom.pose.covariance[35] = pose_cov_yaw_;
  for (size_t i = 0; i < 6; ++i) {
    odom.twist.covariance[i * 6 + i] = twist_cov_;
  }

  odom_pub_->publish(odom);
}

}  // namespace b2w_control_bridge
