// b2w_custom_nav_ws/src/b2w_safety/src/safety_monitor.cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include "scan_gate.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <stdexcept>

using namespace std::chrono_literals;

class SafetyMonitor : public rclcpp::Node
{
public:
  SafetyMonitor()
  : Node("safety_monitor")
  {
    // Parameters
    this->declare_parameter("collision_accel_threshold", 3.0);  // g
    this->declare_parameter("collision_duration_ms", 100);
    const auto imu_topic = this->declare_parameter<std::string>("imu_topic", "/dog_imu_raw");
    const auto scan_topic = this->declare_parameter<std::string>("scan_topic", "/scan");
    scan_timeout_sec_ = this->declare_parameter("scan_timeout_sec", 0.4);
    scan_pause_sec_ = this->declare_parameter("scan_pause_sec", 0.0);
    scan_max_age_sec_ = this->declare_parameter("scan_max_age_sec", 0.0);
    scan_future_tolerance_sec_ = this->declare_parameter("scan_future_tolerance_sec", 0.1);
    scan_min_valid_ranges_ = this->declare_parameter("scan_min_valid_ranges", 0);
    require_scan_ = this->declare_parameter("require_scan", false);
    const auto odom_valid_topic = this->declare_parameter<std::string>(
      "odom_valid_topic", "/b2w_nav/odom_valid");
    odom_valid_timeout_sec_ = this->declare_parameter("odom_valid_timeout_sec", 0.3);
    require_odom_valid_ = this->declare_parameter("require_odom_valid", false);

    if (imu_topic.empty() || scan_topic.empty() || !std::isfinite(scan_timeout_sec_) ||
      scan_timeout_sec_ <= 0.0 || !std::isfinite(scan_pause_sec_) ||
      scan_pause_sec_ < 0.0 ||
      (scan_pause_sec_ > 0.0 && scan_pause_sec_ >= scan_timeout_sec_) ||
      !std::isfinite(scan_max_age_sec_) ||
      scan_max_age_sec_ < 0.0 || !std::isfinite(scan_future_tolerance_sec_) ||
      scan_future_tolerance_sec_ < 0.0 || scan_min_valid_ranges_ < 0 ||
      odom_valid_topic.empty() || !std::isfinite(odom_valid_timeout_sec_) ||
      odom_valid_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("Invalid safety sensor topic or scan timing limit");
    }

    scan_gate_.pause_sec = scan_pause_sec_;
    scan_gate_.timeout_sec = scan_timeout_sec_;
    scan_gate_.max_age_sec = scan_max_age_sec_;
    scan_gate_.future_sec = scan_future_tolerance_sec_;
    scan_gate_.recovery_samples = declare_parameter("scan_recovery_samples", 3);
    scan_gate_.recovery_span_sec = declare_parameter("scan_recovery_span_sec", 0.2);
    scan_gate_.require_resume = declare_parameter("scan_resume_requires_request", true);
    if (scan_gate_.recovery_samples < 1 ||
        !std::isfinite(scan_gate_.recovery_span_sec) || scan_gate_.recovery_span_sec < 0.0 ||
        scan_gate_.recovery_span_sec >= scan_timeout_sec_ ||
        (scan_max_age_sec_ > 0.0 && scan_max_age_sec_ >= scan_timeout_sec_)) {
      throw std::invalid_argument("Invalid scan recovery limits");
    }

    collision_accel_threshold_ = this->get_parameter("collision_accel_threshold").as_double();
    collision_duration_ms_ = this->get_parameter("collision_duration_ms").as_int();

    // Publishers
    estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_safe", 10);

    scan_state_pub_ = create_publisher<std_msgs::msg::String>("/scan_gate_state", 10);
    scan_resume_sub_ = create_subscription<std_msgs::msg::Bool>("/scan_resume", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        // Operator/mission supervisor must first stop the upstream producer.
        // Continuous nonzero commands cannot authorize their own resumption.
        if (!msg->data || estop_latched_ || !require_scan_) { return; }
        updateScanGate();
        if (!odomValidityFresh() || !input_neutral_ ||
            steadySeconds() - last_input_sec_ > 0.3) {
          RCLCPP_WARN(get_logger(), "Scan resume refused: need valid localization and fresh neutral input");
          return;
        }
        if (scan_gate_.resume(steadySeconds(), now().seconds())) {
          has_nav_cmd_ = false;
          last_nav_cmd_ = geometry_msgs::msg::Twist();
          publishScanState();
        }
      });

    // Subscribers
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      std::bind(&SafetyMonitor::imuCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&SafetyMonitor::scanCallback, this, std::placeholders::_1));

    odom_valid_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      odom_valid_topic, 10,
      std::bind(&SafetyMonitor::odomValidCallback, this, std::placeholders::_1));

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&SafetyMonitor::cmdVelCallback, this, std::placeholders::_1));

    // Timer for publishing safe cmd_vel
    timer_ = this->create_wall_timer(
      50ms,
      std::bind(&SafetyMonitor::publishSafeCmdVel, this));

    last_imu_time_ = std::chrono::steady_clock::now();
    last_imu_steady_time_ = std::chrono::steady_clock::now();
    last_cmd_time_ = std::chrono::steady_clock::now();
    collision_start_time_ = std::chrono::steady_clock::now();
    collision_detected_ = false;

    RCLCPP_INFO(this->get_logger(), "SafetyMonitor initialized");
  }

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (estop_latched_) { return; }
    last_imu_time_ = std::chrono::steady_clock::now();
    last_imu_steady_time_ = std::chrono::steady_clock::now();

    double ax = msg->linear_acceleration.x;
    double ay = msg->linear_acceleration.y;
    double az = msg->linear_acceleration.z;

    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az)) {
      triggerEstop();
      return;
    }

    double accel_mag = std::sqrt(ax*ax + ay*ay + az*az) / 9.81;  // in g

    if (accel_mag > collision_accel_threshold_) {
      if (!collision_detected_) {
        collision_start_time_ = std::chrono::steady_clock::now();
        collision_detected_ = true;
      } else {
        const auto duration = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - collision_start_time_).count();
        if (duration > collision_duration_ms_) {
          RCLCPP_ERROR(this->get_logger(), "COLLISION DETECTED! accel=%.2f g", accel_mag);
          triggerEstop();
        }
      }
    } else {
      collision_detected_ = false;
    }
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (estop_latched_) { return; }
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
        !std::isfinite(msg->angular.z)) {
      triggerEstop();
      return;
    }
    input_neutral_ = std::abs(msg->linear.x) < 0.001 &&
      std::abs(msg->linear.y) < 0.001 && std::abs(msg->angular.z) < 0.001;
    last_input_sec_ = steadySeconds();
    if (require_scan_) {
      updateScanGate();
      if (!scan_gate_.ready()) { return; }
    }
    // Do not cache commands produced while TF odometry was invalid. Recovery
    // requires a new command generated after the validity gate opens.
    if (!odomValidityFresh()) { return; }
    last_nav_cmd_ = *msg;
    last_cmd_time_ = std::chrono::steady_clock::now();
    has_nav_cmd_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const auto stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (stamp_ns <= 0 || (has_scan_ && stamp_ns <= last_scan_stamp_ns_)) {
      return;
    }
    // The candidate navigation input has a per-run LiDAR time offset. Once
    // enabled, accept only scans close to the local ROS clock; queued old
    // frames and future-dated frames must not release or refresh the gate.
    if (require_scan_ && scan_max_age_sec_ > 0.0) {
      const double header_age_sec = static_cast<double>(
        this->now().nanoseconds() - stamp_ns) / 1e9;
      if (header_age_sec > scan_max_age_sec_ ||
        header_age_sec < -scan_future_tolerance_sec_) {
        return;
      }
    }
    if (require_scan_ && scan_min_valid_ranges_ > 0) {
      int valid_ranges = 0;
      if (std::isfinite(msg->range_min) && std::isfinite(msg->range_max) &&
        msg->range_min >= 0.0F && msg->range_max > msg->range_min) {
        for (const float range : msg->ranges) {
          if (std::isfinite(range) && range >= msg->range_min &&
            range <= msg->range_max) {
            ++valid_ranges;
            if (valid_ranges >= scan_min_valid_ranges_) { break; }
          }
        }
      }
      if (valid_ranges < scan_min_valid_ranges_) {
        ++rejected_scan_quality_count_;
        if (rejected_scan_quality_count_ <= 3 ||
          rejected_scan_quality_count_ % 100 == 0) {
          RCLCPP_WARN(get_logger(),
            "Scan has too few valid ranges (%d < %d); rejected count=%lu",
            valid_ranges, scan_min_valid_ranges_,
            static_cast<unsigned long>(rejected_scan_quality_count_));
        }
        return;
      }
    }
    if (require_scan_ && !scan_gate_.accept(steadySeconds(), now().seconds(), stamp_ns)) {
      updateScanGate(); return;
    }
    last_scan_stamp_ns_ = stamp_ns;
    has_scan_ = true;
    updateScanGate();
  }

  void odomValidCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (estop_latched_) { return; }
    const bool was_valid = odomValidityFresh();
    // Startup can wait for localization without latching. Once it has become
    // valid, an explicit false or a missing heartbeat requires manual review
    // and a restart; a later true must not silently resume an old goal.
    if (require_odom_valid_ && ever_odom_valid_ && (!msg->data || !was_valid)) {
      RCLCPP_ERROR(get_logger(), "Required validity input %s became invalid",
        odom_valid_sub_->get_topic_name());
      triggerEstop();
      return;
    }
    if (require_odom_valid_ && (!was_valid || !msg->data)) {
      has_nav_cmd_ = false;
      last_nav_cmd_ = geometry_msgs::msg::Twist();
    }
    odom_valid_ = msg->data;
    has_odom_valid_ = true;
    last_odom_valid_time_ = std::chrono::steady_clock::now();
    if (require_odom_valid_ && odom_valid_) { ever_odom_valid_ = true; }
    if (require_odom_valid_ && !odom_valid_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    }
  }

  bool checkRosClockRollback()
  {
    if (!require_odom_valid_) { return false; }
    const auto current_ns = this->now().nanoseconds();
    const bool rolled_back = has_ros_clock_sample_ && current_ns < last_ros_clock_ns_;
    last_ros_clock_ns_ = current_ns;
    has_ros_clock_sample_ = true;
    if (rolled_back) {
      RCLCPP_ERROR(get_logger(), "ROS clock moved backwards; TF validity cannot be trusted");
      triggerEstop();
    }
    return rolled_back;
  }

  bool odomValidityFresh() const
  {
    return !require_odom_valid_ ||
      (has_odom_valid_ && odom_valid_ &&
      std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_odom_valid_time_).count() <=
      odom_valid_timeout_sec_);
  }

  void publishSafeCmdVel()
  {
    if (estop_latched_) {
      publishScanState();
      std_msgs::msg::Bool estop_msg;
      estop_msg.data = true;
      estop_pub_->publish(estop_msg);
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      return;
    }
    if (checkRosClockRollback()) { return; }
    if (require_scan_) {
      updateScanGate();
      if (estop_latched_) { return; }
    }
    // In navigation mode, IMU health is checked even if Nav2 falls silent.
    if (require_scan_ && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_imu_steady_time_).count() > 1.0) {
      RCLCPP_WARN(this->get_logger(), "No IMU data received for over 1 second");
      triggerEstop();
      return;
    }
    if (require_odom_valid_) {
      if (!odomValidityFresh()) {
        if (ever_odom_valid_) {
          RCLCPP_ERROR(get_logger(), "Required validity heartbeat %s timed out",
            odom_valid_sub_->get_topic_name());
          triggerEstop();
          return;
        }
        has_nav_cmd_ = false;
        last_nav_cmd_ = geometry_msgs::msg::Twist();
        cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
        return;
      }
    }
    if (require_scan_ && !scan_gate_.ready()) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      return;
    }
    // Check if we have a recent nav command
    if (!has_nav_cmd_ || std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_cmd_time_).count() > 0.5) {
      // No recent command, publish zero
      geometry_msgs::msg::Twist zero_cmd;
      cmd_vel_pub_->publish(zero_cmd);
      return;
    }

    // Before the first scan, hold zero without latching to allow sensor startup.
    if (require_scan_ && !has_scan_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      return;
    }

    // Check IMU health
    if (!require_scan_ && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_imu_time_).count() > 1.0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "No IMU data received!");
      triggerEstop();
      return;
    }

    // Publish the nav command (already checked for collision)
    cmd_vel_pub_->publish(last_nav_cmd_);
  }

  static double steadySeconds() {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void publishScanState() {
    const auto state = scan_gate_.state();
    std_msgs::msg::String msg; msg.data = state; scan_state_pub_->publish(msg);
    if (state != last_scan_state_) {
      RCLCPP_INFO(get_logger(), "Scan gate: %s", state.c_str());
      last_scan_state_ = state;
    }
  }

  void updateScanGate() {
    if (!require_scan_) { return; }
    scan_gate_.update(steadySeconds(), now().seconds());
    if (!scan_gate_.ready()) {
      has_nav_cmd_ = false;
      last_nav_cmd_ = geometry_msgs::msg::Twist();
    }
    if (scan_gate_.latched() && !estop_latched_) { triggerEstop(); }
    publishScanState();
  }

  void triggerEstop()
  {
    if (estop_latched_) { return; }
    estop_latched_ = true;
    scan_gate_.latch("safety_fault");
    publishScanState();
    RCLCPP_ERROR(this->get_logger(), "Emergency stop latched; restart only after resolving the fault");
    std_msgs::msg::Bool estop_msg;
    estop_msg.data = true;
    estop_pub_->publish(estop_msg);

    // Also send zero velocity
    geometry_msgs::msg::Twist zero_cmd;
    cmd_vel_pub_->publish(zero_cmd);
  }

  ScanGate scan_gate_;
  bool input_neutral_{false};
  double last_input_sec_{0};
  std::string last_scan_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr scan_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scan_resume_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr odom_valid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double collision_accel_threshold_;
  int collision_duration_ms_;
  bool estop_latched_ = false;

  geometry_msgs::msg::Twist last_nav_cmd_;
  bool has_nav_cmd_ = false;
  std::chrono::steady_clock::time_point last_cmd_time_;
  std::chrono::steady_clock::time_point last_imu_time_;
  std::chrono::steady_clock::time_point last_imu_steady_time_;
  std::chrono::steady_clock::time_point last_odom_valid_time_;
  std::chrono::steady_clock::time_point collision_start_time_;
  bool collision_detected_;
  double scan_timeout_sec_;
  double scan_pause_sec_;
  double scan_max_age_sec_;
  double scan_future_tolerance_sec_;
  int scan_min_valid_ranges_;
  std::uint64_t rejected_scan_quality_count_ = 0;
  bool require_scan_ = false;
  bool has_scan_ = false;
  int64_t last_scan_stamp_ns_ = 0;
  double odom_valid_timeout_sec_;
  bool require_odom_valid_ = false;
  bool has_odom_valid_ = false;
  bool odom_valid_ = false;
  bool ever_odom_valid_ = false;
  bool has_ros_clock_sample_ = false;
  int64_t last_ros_clock_ns_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SafetyMonitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
