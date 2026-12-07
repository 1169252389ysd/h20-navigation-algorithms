#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "repack_trace_writer.hpp"
#include "clock_translator.hpp"

namespace
{

struct FieldSpec
{
  std::uint32_t offset{0};
  std::uint8_t datatype{0};
  std::uint32_t count{0};
};

struct PointRecord
{
  float x;
  float y;
  float z;
  float intensity;
  std::uint16_t ring;
  double timestamp;
  std::size_t source_index;
};

bool findField(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name,
  const std::uint8_t datatype, FieldSpec & result)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name) {
      if (field.datatype != datatype || field.count != 1) {
        return false;
      }
      result = {field.offset, field.datatype, field.count};
      return true;
    }
  }
  return false;
}

template<typename T>
bool readValue(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::size_t row,
  const std::size_t column, const FieldSpec & field, T & value)
{
  const std::size_t base =
    row * static_cast<std::size_t>(cloud.row_step) +
    column * static_cast<std::size_t>(cloud.point_step);
  if (base + field.offset + sizeof(T) > cloud.data.size()) {
    return false;
  }
  std::memcpy(&value, cloud.data.data() + base + field.offset, sizeof(T));
  return true;
}

}  // namespace

class B2WPointcloudRepack : public rclcpp::Node
{
public:
  B2WPointcloudRepack()
  : Node("b2w_pointcloud_repack")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/rslidar_points");
    output_topic_ = declare_parameter<std::string>("output_topic", "/points_lio_sam");
    ring_count_ = declare_parameter<int>("ring_count", 32);
    ring_source_ = declare_parameter<std::string>("ring_source", "raw");
    scan_period_ = declare_parameter<double>("scan_period", 0.1);
    source_time_offset_sec_ = declare_parameter<double>("source_time_offset_sec", 0.0);
    clock_translate_ = declare_parameter<bool>("clock_translate", false);
    if (!std::isfinite(source_time_offset_sec_) ||
      (clock_translate_ && source_time_offset_sec_ != 0.0))
    {
      throw std::runtime_error(
              "clock_translate requires source_time_offset_sec=0 and a finite offset");
    }
    const auto trace_csv_path = declare_parameter<std::string>("trace_csv_path", "");
    const bool output_reliable = declare_parameter<bool>("output_reliable", false);
    const int output_depth = declare_parameter<int>("output_depth", 5);

    if (ring_count_ <= 0) {
      throw std::runtime_error("ring_count must be positive");
    }
    if (ring_source_ != "raw" && ring_source_ != "index") {
      throw std::runtime_error("ring_source must be 'raw' or 'index'");
    }
    if (output_depth <= 0) {
      throw std::runtime_error("output_depth must be positive");
    }
    if (!trace_csv_path.empty()) {
      // Keep optional traces inside the explicitly configured project workspace.
      trace_writer_ = std::make_unique<b2w::repack_trace::Writer>(
        trace_csv_path, declare_parameter<std::string>("trace_workspace", std::filesystem::current_path().string()));
      RCLCPP_INFO(get_logger(), "Per-frame trace enabled: %s", trace_csv_path.c_str());
    }

    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(output_depth)).durability_volatile();
    if (output_reliable) {
      output_qos.reliable();
    } else {
      output_qos.best_effort();
    }
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, output_qos);
    RCLCPP_INFO(
      get_logger(), "Output QoS: %s, depth=%d",
      output_reliable ? "reliable" : "best_effort", output_depth);
    // The B2W driver and rosbag both offer RELIABLE PointCloud2 samples.  A
    // BEST_EFFORT reader was not receiving them on H20's FastDDS path.
    const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, input_qos,
      std::bind(&B2WPointcloudRepack::pointCloudCallback, this, std::placeholders::_1));
  }

  ~B2WPointcloudRepack() override
  {
    if (trace_writer_) {
      trace_writer_->close();
      RCLCPP_INFO(
        get_logger(), "Per-frame trace closed: queue_dropped=%llu write_failed=%s",
        static_cast<unsigned long long>(trace_writer_->queueDropped()),
        trace_writer_->writeFailed() ? "true" : "false");
    }
  }

private:
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr input)
  {
    using sensor_msgs::msg::PointField;

    double header_shift_sec = source_time_offset_sec_;
    if (clock_translate_) {
      const double source_stamp =
        input->header.stamp.sec + input->header.stamp.nanosec * 1e-9;
      const double arrival = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      if (!std::isfinite(source_stamp) || source_stamp <= 0.0) {
        return;
      }
      const auto translated = clock_translator_.translate(source_stamp, arrival);
      if (!translated.converged) {
        return;  // Never publish a future-dated scan during clock warmup.
      }
      header_shift_sec = translated.stamp - source_stamp;
    }

    const bool tracing = static_cast<bool>(trace_writer_);
    b2w::repack_trace::Row trace_row;
    if (tracing) {
      trace_row.frame_index = ++trace_frame_index_;
      trace_row.input_header_ns = b2w::repack_trace::stampNanoseconds(
        input->header.stamp.sec, input->header.stamp.nanosec);
      trace_row.callback_entry_mono_ns = b2w::repack_trace::monotonicNanoseconds();
      trace_row.input_width = input->width;
      trace_row.input_height = input->height;
      trace_row.input_bytes = input->data.size();
    }
    const auto record_drop = [this, tracing, &trace_row](b2w::repack_trace::DropReason reason) {
        if (tracing) {
          trace_row.drop_reason = reason;
          trace_writer_->enqueue(trace_row);
        }
      };

    if (input->is_bigendian) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Big-endian PointCloud2 is not supported; frame dropped.");
      record_drop(b2w::repack_trace::DropReason::big_endian);
      return;
    }

    FieldSpec x_field;
    FieldSpec y_field;
    FieldSpec z_field;
    FieldSpec intensity_field;
    FieldSpec ring_field;
    FieldSpec timestamp_field;
    const bool schema_valid =
      findField(*input, "x", PointField::FLOAT32, x_field) &&
      findField(*input, "y", PointField::FLOAT32, y_field) &&
      findField(*input, "z", PointField::FLOAT32, z_field) &&
      findField(*input, "intensity", PointField::FLOAT32, intensity_field) &&
      findField(*input, "timestamp", PointField::FLOAT64, timestamp_field);
    const bool have_raw_ring = findField(*input, "ring", PointField::UINT16, ring_field);
    if (!schema_valid) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Expected x/y/z/intensity FLOAT32 and timestamp FLOAT64; frame dropped.");
      record_drop(b2w::repack_trace::DropReason::invalid_fields);
      return;
    }

    const std::size_t width = input->width;
    const std::size_t height = input->height;
    const std::size_t point_count = width * height;
    const std::size_t minimum_row_step =
      width * static_cast<std::size_t>(input->point_step);
    if (point_count == 0 || input->point_step == 0 ||
      input->row_step < minimum_row_step ||
      static_cast<std::size_t>(input->row_step) * height > input->data.size())
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "PointCloud2 dimensions/row_step/data size are inconsistent; frame dropped.");
      record_drop(b2w::repack_trace::DropReason::invalid_dimensions);
      return;
    }

    std::vector<PointRecord> points;
    points.reserve(point_count);
    double scan_start_time = std::numeric_limits<double>::infinity();
    double scan_end_time = -std::numeric_limits<double>::infinity();
    double previous_timestamp = 0.0;
    bool have_previous_timestamp = false;
    std::size_t raw_timestamp_reversals = 0;
    std::size_t dropped_points = 0;
    std::size_t invalid_raw_rings = 0;
    std::size_t raw_index_mismatches = 0;

    for (std::size_t row = 0; row < height; ++row) {
      for (std::size_t column = 0; column < width; ++column) {
        const std::size_t source_index = row * width + column;
        float x;
        float y;
        float z;
        float intensity;
        double timestamp;
        const bool readable =
          readValue(*input, row, column, x_field, x) &&
          readValue(*input, row, column, y_field, y) &&
          readValue(*input, row, column, z_field, z) &&
          readValue(*input, row, column, intensity_field, intensity) &&
          readValue(*input, row, column, timestamp_field, timestamp);
        if (!readable || !std::isfinite(timestamp)) {
          ++dropped_points;
          continue;
        }

        scan_start_time = std::min(scan_start_time, timestamp);
        scan_end_time = std::max(scan_end_time, timestamp);
        if (have_previous_timestamp && timestamp < previous_timestamp) {
          ++raw_timestamp_reversals;
        }
        previous_timestamp = timestamp;
        have_previous_timestamp = true;

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
          !std::isfinite(intensity))
        {
          ++dropped_points;
          continue;
        }

        const auto index_ring =
          static_cast<std::uint16_t>(source_index % static_cast<std::size_t>(ring_count_));
        std::uint16_t raw_ring = 0;
        const bool raw_ring_valid = have_raw_ring &&
          readValue(*input, row, column, ring_field, raw_ring) && raw_ring < ring_count_;
        if (!raw_ring_valid) {
          ++invalid_raw_rings;
        } else if (raw_ring != index_ring) {
          ++raw_index_mismatches;
        }
        const auto selected_ring = ring_source_ == "raw" && raw_ring_valid ? raw_ring : index_ring;
        points.push_back({x, y, z, intensity, selected_ring, timestamp, source_index});
      }
    }

    if (points.empty() || !std::isfinite(scan_start_time) ||
      !std::isfinite(scan_end_time))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Frame has no finite points; frame dropped.");
      record_drop(b2w::repack_trace::DropReason::no_finite_points);
      return;
    }

    std::stable_sort(
      points.begin(), points.end(),
      [](const PointRecord & lhs, const PointRecord & rhs) {
        if (lhs.timestamp != rhs.timestamp) {
          return lhs.timestamp < rhs.timestamp;
        }
        return lhs.source_index < rhs.source_index;
      });

    sensor_msgs::msg::PointCloud2 output;
    output.header = input->header;
    const auto scan_start_nanoseconds =
      static_cast<std::int64_t>(std::llround(scan_start_time * 1e9)) +
      static_cast<std::int64_t>(std::llround(header_shift_sec * 1e9));
    output.header.stamp.sec =
      static_cast<std::int32_t>(scan_start_nanoseconds / 1000000000LL);
    output.header.stamp.nanosec =
      static_cast<std::uint32_t>(scan_start_nanoseconds % 1000000000LL);
    output.height = 1;
    output.width = static_cast<std::uint32_t>(points.size());
    output.is_bigendian = false;
    output.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2Fields(
      6,
      "x", 1, PointField::FLOAT32,
      "y", 1, PointField::FLOAT32,
      "z", 1, PointField::FLOAT32,
      "intensity", 1, PointField::FLOAT32,
      "ring", 1, PointField::UINT16,
      "time", 1, PointField::FLOAT32);
    modifier.resize(points.size());
    output.height = 1;
    output.width = static_cast<std::uint32_t>(points.size());
    output.row_step = output.point_step * output.width;

    sensor_msgs::PointCloud2Iterator<float> output_x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> output_y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> output_z(output, "z");
    sensor_msgs::PointCloud2Iterator<float> output_intensity(output, "intensity");
    sensor_msgs::PointCloud2Iterator<std::uint16_t> output_ring(output, "ring");
    sensor_msgs::PointCloud2Iterator<float> output_time(output, "time");

    for (const auto & point : points) {
      *output_x = point.x;
      *output_y = point.y;
      *output_z = point.z;
      *output_intensity = point.intensity;
      *output_ring = point.ring;
      *output_time = static_cast<float>(point.timestamp - scan_start_time);
      ++output_x;
      ++output_y;
      ++output_z;
      ++output_intensity;
      ++output_ring;
      ++output_time;
    }

    if (tracing) {
      trace_row.output_header_ns = b2w::repack_trace::stampNanoseconds(
        output.header.stamp.sec, output.header.stamp.nanosec);
      trace_row.transform_complete_mono_ns = b2w::repack_trace::monotonicNanoseconds();
      trace_row.output_width = output.width;
      trace_row.output_bytes = output.data.size();
    }

    ++published_frames_;
    if (published_frames_ == 1 || published_frames_ % 100 == 0) {
      RCLCPP_INFO(
        get_logger(),
        "Repacked frame %zu: raw=%zu valid=%zu dropped=%zu invalid_raw_rings=%zu "
        "raw_index_mismatches=%zu ring_source=%s source_time_offset=%.6f "
        "raw_time_reversals=%zu "
        "output=height:%u width:%u dense:%s time_span=%.6f s",
        published_frames_, point_count, points.size(), dropped_points,
        invalid_raw_rings, raw_index_mismatches, ring_source_.c_str(), source_time_offset_sec_,
        raw_timestamp_reversals, output.height, output.width,
        output.is_dense ? "true" : "false", scan_end_time - scan_start_time);
    }
    if (ring_source_ == "raw" && invalid_raw_rings > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%zu valid points had no usable raw ring; index-modulo fallback was used.",
        invalid_raw_rings);
    }

    if (scan_end_time - scan_start_time > scan_period_ * 1.25) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Point timestamp span %.6f s exceeds expected scan period %.6f s.",
        scan_end_time - scan_start_time, scan_period_);
    }

    publisher_->publish(output);
    if (tracing) {
      trace_row.publish_return_mono_ns = b2w::repack_trace::monotonicNanoseconds();
      trace_writer_->enqueue(trace_row);
    }
  }

  std::string input_topic_;
  std::string output_topic_;
  int ring_count_;
  std::string ring_source_;
  double scan_period_;
  double source_time_offset_sec_;
  bool clock_translate_;
  b2w::ClockTranslator clock_translator_;
  std::size_t published_frames_{0};
  std::uint64_t trace_frame_index_{0};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  std::unique_ptr<b2w::repack_trace::Writer> trace_writer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<B2WPointcloudRepack>());
  rclcpp::shutdown();
  return 0;
}
