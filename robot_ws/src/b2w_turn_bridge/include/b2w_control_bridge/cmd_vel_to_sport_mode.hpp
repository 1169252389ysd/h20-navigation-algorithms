// b2w_custom_nav_ws/src/b2w_control_bridge/include/b2w_control_bridge/cmd_vel_to_sport_mode.hpp
#ifndef B2W_CONTROL_BRIDGE__CMD_VEL_TO_SPORT_MODE_HPP_
#define B2W_CONTROL_BRIDGE__CMD_VEL_TO_SPORT_MODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <unitree_api/msg/request.hpp>
#include <unitree_api/msg/response.hpp>
#include <chrono>

namespace b2w_control_bridge
{

class CmdVelToSportMode : public rclcpp::Node
{
public:
  CmdVelToSportMode();

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void enableCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void estopCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void responseCallback(const unitree_api::msg::Response::SharedPtr msg);
  void timerCallback();
  void publishArmedState();
  void publishMove(float vx, float vy, float vyaw);
  void publishStopMove();
  void publishSwitchGait(int32_t gait);
  void stopAndLatch(const char * reason);

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr response_sub_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_req_pub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
  bool stop_on_zero_ = false;

  // Velocity limits (机器人硬上限: vx [-0.8,1.2] m/s, vy [-0.4,0.4],
  // vyaw [-0.75,0.75] rad/s; 以下默认值更保守)
  double max_vx_;
  double max_vy_;
  double max_yaw_rate_;
  double max_in_place_yaw_rate_;
  double max_linear_accel_;
  double max_yaw_accel_;
  double max_yaw_decel_;
  int32_t gait_;
  bool switch_gait_on_enable_ = false;
  bool armed_ = false;
  bool fault_latched_ = false;
  bool input_neutral_ = false;
  int64_t request_id_ = 1;
  int64_t first_request_id_ = 1;

  // 最新限幅后的指令, 由 20 Hz 定时器持续发送
  float cmd_vx_ = 0.0F;
  float cmd_vy_ = 0.0F;
  float cmd_vyaw_ = 0.0F;
  float sent_vx_ = 0.0F;
  float sent_vy_ = 0.0F;
  float sent_vyaw_ = 0.0F;

  // Watchdog: 超过 cmd_timeout_ 无新 /cmd_vel_safe 则发零速度 Move
  // (SDK 本身 0.5~1 s 无 Move 也会自动停车, 双保险)
  std::chrono::steady_clock::time_point last_cmd_time_;
  std::chrono::steady_clock::time_point last_input_time_;
  std::chrono::steady_clock::time_point last_pub_time_;
  double cmd_timeout_;
  // Zero disables this optional trial deadline; expiry latches until restart.
  double max_enable_duration_sec_;
  std::chrono::steady_clock::time_point enabled_at_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

}  // namespace b2w_control_bridge

#endif  // B2W_CONTROL_BRIDGE__CMD_VEL_TO_SPORT_MODE_HPP_
