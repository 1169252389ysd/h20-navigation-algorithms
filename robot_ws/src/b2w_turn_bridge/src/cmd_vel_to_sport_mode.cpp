#include "b2w_control_bridge/cmd_vel_to_sport_mode.hpp"

#include "b2w_control_bridge/yaw_slew.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

namespace b2w_control_bridge
{
static constexpr int32_t API_ID_MOVE = 1008;
static constexpr int32_t API_ID_STOP_MOVE = 1003;
static constexpr int32_t API_ID_SWITCH_GAIT = 1011;

CmdVelToSportMode::CmdVelToSportMode()
: Node("cmd_vel_to_sport_mode")
{
  max_vx_ = declare_parameter("max_vx", 0.3);
  max_vy_ = declare_parameter("max_vy", 0.2);
  max_yaw_rate_ = declare_parameter("max_yaw_rate", 0.5);
  max_in_place_yaw_rate_ = declare_parameter("max_in_place_yaw_rate", max_yaw_rate_);
  max_linear_accel_ = declare_parameter("max_linear_accel", 0.4);
  max_yaw_accel_ = declare_parameter("max_yaw_accel", 0.8);
  max_yaw_decel_ = declare_parameter("max_yaw_decel", max_yaw_accel_);
  cmd_timeout_ = declare_parameter("cmd_timeout", 0.5);
  max_enable_duration_sec_ = declare_parameter("max_enable_duration_sec", 0.0);
  stop_on_zero_ = declare_parameter("stop_on_zero", false);
  gait_ = static_cast<int32_t>(declare_parameter("gait", 0));
  switch_gait_on_enable_ = declare_parameter("switch_gait_on_enable", false);
  if (!std::isfinite(max_vx_) || max_vx_ <= 0 || max_vx_ > 0.8 ||
      !std::isfinite(max_vy_) || max_vy_ <= 0 || max_vy_ > 0.4 ||
      !std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0 || max_yaw_rate_ > 0.75 ||
      !std::isfinite(max_in_place_yaw_rate_) || max_in_place_yaw_rate_ < max_yaw_rate_ || max_in_place_yaw_rate_ > 0.75 ||
      !std::isfinite(max_linear_accel_) || max_linear_accel_ <= 0 ||
      !std::isfinite(max_yaw_accel_) || max_yaw_accel_ <= 0 ||
      !std::isfinite(max_yaw_decel_) || max_yaw_decel_ <= 0 ||
      !std::isfinite(cmd_timeout_) || cmd_timeout_ <= 0 ||
      !std::isfinite(max_enable_duration_sec_) || max_enable_duration_sec_ < 0 ||
      gait_ < 0 || gait_ > 1) {
    throw std::invalid_argument("Invalid B2W control limits, timeout, or gait");
  }
  request_id_ = static_cast<int64_t>(
    std::chrono::steady_clock::now().time_since_epoch().count() & 0x7fffffffffffffffLL);
  first_request_id_ = request_id_;
  armed_pub_ = create_publisher<std_msgs::msg::Bool>("/control_armed", 1);
  sport_req_pub_ = create_publisher<unitree_api::msg::Request>("/api/sport/request", 1);
  response_sub_ = create_subscription<unitree_api::msg::Response>(
    "/api/sport/response", rclcpp::QoS(10).best_effort(),
    std::bind(&CmdVelToSportMode::responseCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_safe", 10, std::bind(&CmdVelToSportMode::cmdVelCallback, this, std::placeholders::_1));
  enable_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/control_enable", 10,
    std::bind(&CmdVelToSportMode::enableCallback, this, std::placeholders::_1));
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/emergency_stop", 10,
    std::bind(&CmdVelToSportMode::estopCallback, this, std::placeholders::_1));
  last_pub_time_ = std::chrono::steady_clock::now();
  pub_timer_ = create_wall_timer(50ms, std::bind(&CmdVelToSportMode::timerCallback, this));
  RCLCPP_INFO(get_logger(), "B2W bridge DISARMED; no sport requests until /control_enable=true");
}

void CmdVelToSportMode::enableCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg->data) {
    if (armed_) { publishStopMove(); }
    armed_ = false;
    cmd_vx_ = cmd_vy_ = cmd_vyaw_ = 0.0F;
    sent_vx_ = sent_vy_ = sent_vyaw_ = 0.0F;
    publishArmedState();
    return;
  }
  if (fault_latched_) {
    RCLCPP_ERROR(get_logger(), "Control fault latched; resolve it and restart the bridge");
    return;
  }
  if (armed_) { return; }
  const double input_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - last_input_time_).count();
  if (!input_neutral_ || input_age > cmd_timeout_) {
    RCLCPP_WARN(get_logger(), "Refusing to arm: need a fresh neutral /cmd_vel_safe");
    return;
  }
  if (!armed_) {
    armed_ = true;
    cmd_vx_ = cmd_vy_ = cmd_vyaw_ = 0.0F;
    sent_vx_ = sent_vy_ = sent_vyaw_ = 0.0F;
    last_cmd_time_ = std::chrono::steady_clock::time_point{};
    last_pub_time_ = std::chrono::steady_clock::now();
    enabled_at_ = last_pub_time_;
    if (switch_gait_on_enable_) { publishSwitchGait(gait_); }
    publishArmedState();
    RCLCPP_WARN(get_logger(), "B2W control ARMED; waiting for a fresh /cmd_vel_safe");
  }
}

void CmdVelToSportMode::estopCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) { stopAndLatch("emergency_stop received"); }
}

void CmdVelToSportMode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
      !std::isfinite(msg->angular.z)) {
    stopAndLatch("non-finite /cmd_vel_safe received");
    return;
  }
  const bool was_neutral = input_neutral_;
  input_neutral_ = std::abs(msg->linear.x) < 0.001 &&
    std::abs(msg->linear.y) < 0.001 && std::abs(msg->angular.z) < 0.001;
  last_input_time_ = std::chrono::steady_clock::now();
  if (!armed_ || fault_latched_) { return; }
  // Trial opt-in: zero/cancel bypasses the normal slew and requests STOP once.
  // Default false preserves the existing production bridge behavior.
  if (stop_on_zero_ && input_neutral_) {
    cmd_vx_ = cmd_vy_ = cmd_vyaw_ = 0.0F;
    sent_vx_ = sent_vy_ = sent_vyaw_ = 0.0F;
    if (!was_neutral) { publishStopMove(); }
    last_cmd_time_ = std::chrono::steady_clock::now();
    return;
  }
  cmd_vx_ = static_cast<float>(std::clamp(msg->linear.x, -max_vx_, max_vx_));
  cmd_vy_ = static_cast<float>(std::clamp(msg->linear.y, -max_vy_, max_vy_));
  const double yaw_limit = msg->linear.x == 0.0 && msg->linear.y == 0.0 ? max_in_place_yaw_rate_ : max_yaw_rate_;
  cmd_vyaw_ = static_cast<float>(std::clamp(msg->angular.z, -yaw_limit, yaw_limit));
  last_cmd_time_ = std::chrono::steady_clock::now();
}

void CmdVelToSportMode::timerCallback()
{
  publishArmedState();
  if (!armed_ || fault_latched_) { return; }
  const auto now = std::chrono::steady_clock::now();
  // Independent of Nav2 progress, incoming commands, and ROS clock changes.
  if (max_enable_duration_sec_ > 0.0 &&
      std::chrono::duration<double>(now - enabled_at_).count() >= max_enable_duration_sec_) {
    stopAndLatch("maximum enable duration reached");
    return;
  }
  const double input_age = std::chrono::duration<double>(now - last_input_time_).count();
  if (input_age > cmd_timeout_) {
    stopAndLatch("/cmd_vel_safe heartbeat timed out");
    return;
  }
  const double age = std::chrono::duration<double>(now - last_cmd_time_).count();
  if (age > cmd_timeout_) {
    sent_vx_ = sent_vy_ = sent_vyaw_ = 0.0F;
  } else {
    const double dt = std::clamp(
      std::chrono::duration<double>(now - last_pub_time_).count(), 0.0, 0.1);
    const auto step = [dt](float current, float target, double accel) {
      return static_cast<float>(current + std::clamp(
        static_cast<double>(target - current), -accel * dt, accel * dt));
    };
    sent_vx_ = step(sent_vx_, cmd_vx_, max_linear_accel_);
    sent_vy_ = step(sent_vy_, cmd_vy_, max_linear_accel_);
    sent_vyaw_ = yawStep(sent_vyaw_, cmd_vyaw_, max_yaw_accel_, max_yaw_decel_, dt);
  }
  // Apply the coupled envelope after slew: residual translation must never
  // inherit the higher pure-turn allowance, in either transition direction.
  const float yaw_limit = static_cast<float>(sent_vx_ == 0.0F && sent_vy_ == 0.0F ? max_in_place_yaw_rate_ : max_yaw_rate_);
  sent_vyaw_ = std::clamp(sent_vyaw_, -yaw_limit, yaw_limit);
  publishMove(sent_vx_, sent_vy_, sent_vyaw_);
  last_pub_time_ = now;
}

void CmdVelToSportMode::responseCallback(const unitree_api::msg::Response::SharedPtr msg)
{
  const auto id = msg->header.identity.id;
  if (id < first_request_id_ || id >= request_id_ || !armed_) { return; }
  if (msg->header.status.code != 0) {
    RCLCPP_ERROR(get_logger(), "Sport request %ld failed: code %d",
      static_cast<long>(id), msg->header.status.code);
    stopAndLatch("sport service rejected a command");
  }
}

void CmdVelToSportMode::stopAndLatch(const char * reason)
{
  if (fault_latched_) { return; }
  fault_latched_ = true;
  if (armed_) { publishStopMove(); }
  armed_ = false;
  cmd_vx_ = cmd_vy_ = cmd_vyaw_ = 0.0F;
  sent_vx_ = sent_vy_ = sent_vyaw_ = 0.0F;
  publishArmedState();
  RCLCPP_ERROR(get_logger(), "B2W control stopped and latched: %s", reason);
}

void CmdVelToSportMode::publishArmedState()
{
  std_msgs::msg::Bool msg;
  msg.data = armed_ && !fault_latched_;
  armed_pub_->publish(msg);
}

void CmdVelToSportMode::publishMove(float vx, float vy, float vyaw)
{
  unitree_api::msg::Request req;
  req.header.identity.id = request_id_++;
  req.header.identity.api_id = API_ID_MOVE;
  char buf[96];
  std::snprintf(buf, sizeof(buf), "{\"x\":%.3f,\"y\":%.3f,\"z\":%.3f}", vx, vy, vyaw);
  req.parameter = buf;
  sport_req_pub_->publish(req);
}

void CmdVelToSportMode::publishStopMove()
{
  unitree_api::msg::Request req;
  req.header.identity.id = request_id_++;
  req.header.identity.api_id = API_ID_STOP_MOVE;
  sport_req_pub_->publish(req);
}

void CmdVelToSportMode::publishSwitchGait(int32_t gait)
{
  unitree_api::msg::Request req;
  req.header.identity.id = request_id_++;
  req.header.identity.api_id = API_ID_SWITCH_GAIT;
  req.parameter = "{\"data\":" + std::to_string(gait) + "}";
  sport_req_pub_->publish(req);
}
}  // namespace b2w_control_bridge
