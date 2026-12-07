// Copyright 2026 B2W custom navigation contributors.
// SPDX-License-Identifier: MIT
//
// Projection parameters and scan-bin convention follow the ROS Humble
// pointcloud_to_laserscan node. This adapter uses a Reliable cloud reader for
// the project's Reliable /points publisher and keeps the TF conversion path.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "ground_plane.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace b2w_pointcloud_utils
{

class ReliablePointCloudToLaserScan final : public rclcpp::Node
{
public:
  ReliablePointCloudToLaserScan()
  : rclcpp::Node("pointcloud_to_laserscan")
  {
    target_frame_ = declare_parameter<std::string>("target_frame", "");
    tolerance_ = declare_parameter<double>("transform_tolerance", 0.01);
    queue_size_ = declare_parameter<int>("queue_size", 50);
    max_cloud_age_sec_ = declare_parameter<double>("max_cloud_age_sec", 0.0);
    future_tolerance_sec_ = declare_parameter<double>("future_tolerance_sec", 0.1);
    ground_relative_ = declare_parameter<bool>("ground_relative_height", false);
    ground_min_height_ = declare_parameter<double>("min_height_above_ground", 0.10);
    if (!std::isfinite(ground_min_height_) || ground_min_height_<0. || ground_min_height_>1.)
      throw std::invalid_argument("invalid ground relative height");
    min_height_ = declare_parameter<double>("min_height", std::numeric_limits<double>::lowest());
    max_height_ = declare_parameter<double>("max_height", std::numeric_limits<double>::max());
    angle_min_ = declare_parameter<double>("angle_min", -M_PI);
    angle_max_ = declare_parameter<double>("angle_max", M_PI);
    angle_increment_ = declare_parameter<double>("angle_increment", M_PI / 180.0);
    scan_time_ = declare_parameter<double>("scan_time", 1.0 / 30.0);
    range_min_ = declare_parameter<double>("range_min", 0.0);
    range_max_ = declare_parameter<double>("range_max", std::numeric_limits<double>::max());
    use_inf_ = declare_parameter<bool>("use_inf", true);
    inf_epsilon_ = declare_parameter<double>("inf_epsilon", 1.0);

    if (!std::isfinite(max_cloud_age_sec_) || max_cloud_age_sec_ < 0.0 ||
      !std::isfinite(future_tolerance_sec_) || future_tolerance_sec_ < 0.0 ||
      queue_size_ < 1 || !std::isfinite(tolerance_) || tolerance_ < 0.0 ||
      !std::isfinite(min_height_) || !std::isfinite(max_height_) || min_height_ > max_height_ ||
      !std::isfinite(angle_min_) || !std::isfinite(angle_max_) || angle_min_ >= angle_max_ ||
      !std::isfinite(angle_increment_) || angle_increment_ <= 0.0 ||
      !std::isfinite(scan_time_) || scan_time_ <= 0.0 ||
      !std::isfinite(range_min_) || range_min_ < 0.0 ||
      !std::isfinite(range_max_) || range_max_ <= range_min_ ||
      !std::isfinite(inf_epsilon_) || inf_epsilon_ < 0.0)
    {
      throw std::invalid_argument("invalid cloud-to-scan parameter range");
    }

    const auto bin_count = std::ceil((angle_max_ - angle_min_) / angle_increment_);
    if (!std::isfinite(bin_count) || bin_count < 1.0 || bin_count > 1000000.0) {
      throw std::invalid_argument("scan angle configuration gives invalid bin count");
    }
    ranges_size_ = static_cast<std::size_t>(bin_count);

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    if (!target_frame_.empty()) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(queue_size_)).reliable().durability_volatile();
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud_in", cloud_qos,
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {on_cloud(msg);});
    RCLCPP_INFO(
      get_logger(), "cloud_in Reliable depth=%d, scan target_frame='%s'",
      queue_size_, target_frame_.c_str());
  }

private:
  void report_failure(const char * reason, std::uint64_t count, const std::string & detail)
  {
    // Report the first few failures and continued failures without flooding logs.
    if (count <= 3 || count % 100 == 0) {
      RCLCPP_WARN(
        get_logger(), "%s; count=%lu; %s", reason,
        static_cast<unsigned long>(count), detail.c_str());
    }
  }

  bool fresh_cloud(const sensor_msgs::msg::PointCloud2 & cloud) {
    if (max_cloud_age_sec_ <= 0.0) { return true; }
    const auto stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
    const double age = static_cast<double>(now().nanoseconds() - stamp) / 1e9;
    if (stamp <= 0 || stamp <= last_published_stamp_ || age > max_cloud_age_sec_ ||
        age < -future_tolerance_sec_) {
      report_failure("navigation cloud stale/future/nonmonotonic", ++stale_clouds_,
        "original stamp retained; scan not published");
      return false;
    }
    return true;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr input)
  {
    ++received_;
    if (!fresh_cloud(*input)) { return; }
    if (input->header.frame_id.empty()) {
      report_failure("empty cloud frame_id", ++bad_clouds_, "scan not published");
      return;
    }

    const sensor_msgs::msg::PointCloud2 * cloud = input.get();
    sensor_msgs::msg::PointCloud2 transformed;
    if (!target_frame_.empty() && target_frame_ != input->header.frame_id) {
      try {
        tf_buffer_->transform(
          *input, transformed, target_frame_, tf2::durationFromSec(tolerance_));
        cloud = &transformed;
      } catch (const tf2::TransformException & error) {
        report_failure("cloud TF unavailable", ++tf_failures_, error.what());
        return;
      } catch (const std::exception & error) {
        report_failure("cloud TF conversion failed", ++bad_clouds_, error.what());
        return;
      }
    }

    b2w_ground::Plane ground;
    if (ground_relative_) {
      std::vector<b2w_ground::Point> points;
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z");
        for(;x!=x.end();++x,++y,++z)points.push_back({*x,*y,*z});
        ground=b2w_ground::fit(points);
      } catch(const std::exception& e) {
        report_failure("ground XYZ unavailable",++ground_failures_,e.what());return;
      }
      if(!ground.valid) {
        report_failure("ground plane not reliable",++ground_failures_,"scan withheld; no empty/free scan fallback");return;
      }
      if (received_%100==1) RCLCPP_INFO(get_logger(),
        "Ground z=%.4fx%+.4fy%+.4f; support=%lu; obstacle height >= %.3fm",ground.a,ground.b,ground.c,
        static_cast<unsigned long>(ground.support),ground_min_height_);
    }

    sensor_msgs::msg::LaserScan scan;
    scan.header = input->header;
    if (!target_frame_.empty()) {
      scan.header.frame_id = target_frame_;
    }
    scan.angle_min = static_cast<float>(angle_min_);
    scan.angle_max = static_cast<float>(angle_max_);
    scan.angle_increment = static_cast<float>(angle_increment_);
    scan.time_increment = 0.0F;
    scan.scan_time = static_cast<float>(scan_time_);
    scan.range_min = static_cast<float>(range_min_);
    scan.range_max = static_cast<float>(range_max_);
    scan.ranges.assign(
      ranges_size_, use_inf_ ? std::numeric_limits<float>::infinity() :
      static_cast<float>(range_max_ + inf_epsilon_));

    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*cloud, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
          (!ground_relative_ && *z < min_height_) || *z > max_height_)
        {
          continue;
        }
        if(ground_relative_ && !b2w_ground::obstacle(ground,{*x,*y,*z},ground_min_height_))continue;
        const double distance = std::hypot(*x, *y);
        if (distance < range_min_ || distance > range_max_) {
          continue;
        }
        const double bearing = std::atan2(*y, *x);
        if (bearing < angle_min_ || bearing > angle_max_) {
          continue;
        }
        const auto bin = static_cast<std::size_t>((bearing - angle_min_) / angle_increment_);
        if (bin < scan.ranges.size() && distance < scan.ranges[bin]) {
          scan.ranges[bin] = static_cast<float>(distance);
        }
      }
    } catch (const std::exception & error) {
      report_failure("cloud lacks usable XYZ fields", ++bad_clouds_, error.what());
      return;
    }

    // Processing/TF waits must not turn an acceptable input into a stale output.
    if (!fresh_cloud(*input)) { return; }
    scan_pub_->publish(scan);
    last_published_stamp_ = rclcpp::Time(input->header.stamp).nanoseconds();
    ++published_;
  }

  std::string target_frame_;
  double tolerance_{};
  int queue_size_{};
  double max_cloud_age_sec_{};
  double future_tolerance_sec_{};
  std::int64_t last_published_stamp_{};
  std::uint64_t stale_clouds_{};
  bool ground_relative_{};
  double ground_min_height_{};
  std::uint64_t ground_failures_{};
  double min_height_{};
  double max_height_{};
  double angle_min_{};
  double angle_max_{};
  double angle_increment_{};
  double scan_time_{};
  double range_min_{};
  double range_max_{};
  double inf_epsilon_{};
  bool use_inf_{};
  std::size_t ranges_size_{};
  std::uint64_t received_{};
  std::uint64_t published_{};
  std::uint64_t tf_failures_{};
  std::uint64_t bad_clouds_{};
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace b2w_pointcloud_utils

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<b2w_pointcloud_utils::ReliablePointCloudToLaserScan>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("pointcloud_to_laserscan"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
