#pragma once

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <time.h>

#include <fcntl.h>
#include <unistd.h>

namespace b2w::repack_trace
{

enum class DropReason
{
  none,
  big_endian,
  invalid_fields,
  invalid_dimensions,
  no_finite_points,
};

struct Row
{
  std::uint64_t frame_index{0};
  std::int64_t input_header_ns{0};
  std::optional<std::int64_t> output_header_ns;
  std::int64_t callback_entry_mono_ns{0};
  std::optional<std::int64_t> transform_complete_mono_ns;
  std::optional<std::int64_t> publish_return_mono_ns;
  std::uint32_t input_width{0};
  std::uint32_t input_height{0};
  std::size_t input_bytes{0};
  std::optional<std::uint32_t> output_width;
  std::optional<std::size_t> output_bytes;
  DropReason drop_reason{DropReason::none};
  std::uint64_t trace_queue_dropped_total{0};
};

inline std::int64_t monotonicNanoseconds()
{
  timespec now{};
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
    throw std::runtime_error("clock_gettime(CLOCK_MONOTONIC) failed");
  }
  return static_cast<std::int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
}

inline std::int64_t stampNanoseconds(std::int32_t sec, std::uint32_t nanosec)
{
  return static_cast<std::int64_t>(sec) * 1000000000LL + nanosec;
}

inline const char * dropReasonName(DropReason reason)
{
  switch (reason) {
    case DropReason::none: return "";
    case DropReason::big_endian: return "big_endian";
    case DropReason::invalid_fields: return "invalid_fields";
    case DropReason::invalid_dimensions: return "invalid_dimensions";
    case DropReason::no_finite_points: return "no_finite_points";
  }
  return "unknown";
}

class Writer
{
public:
  // The root must already exist. A new CSV is required so an older trace cannot be overwritten.
  Writer(
    const std::filesystem::path & output_path,
    const std::filesystem::path & allowed_root,
    std::size_t queue_capacity = 8192)
  : queue_capacity_(queue_capacity)
  {
    if (!output_path.is_absolute() || !allowed_root.is_absolute() || queue_capacity_ == 0) {
      throw std::invalid_argument("trace path/root must be absolute and queue capacity positive");
    }
    const auto root = std::filesystem::canonical(allowed_root);
    const auto parent = std::filesystem::canonical(output_path.parent_path());
    const auto name = output_path.filename();
    if (name.empty() || name == "." || name == ".." || !isInside(parent, root)) {
      throw std::invalid_argument("trace CSV must be inside the allowed workspace");
    }
    const auto resolved_output = parent / name;
    const int fd = ::open(
      resolved_output.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0640);
    if (fd < 0) {
      throw std::runtime_error(
              "cannot create new trace CSV " + resolved_output.string() + ": " +
              std::strerror(errno));
    }
    output_ = ::fdopen(fd, "w");
    if (output_ == nullptr) {
      const int saved_errno = errno;
      ::close(fd);
      throw std::runtime_error("fdopen trace CSV failed: " + std::string(std::strerror(saved_errno)));
    }
    const char * header =
      "record_kind,frame_index,input_header_ns,output_header_ns,"
      "callback_entry_mono_ns,transform_complete_mono_ns,publish_return_mono_ns,"
      "input_width,input_height,input_bytes,output_width,output_bytes,"
      "drop_reason,trace_queue_dropped_total\n";
    if (std::fputs(header, output_) == EOF || std::fflush(output_) != 0) {
      const int saved_errno = errno;
      std::fclose(output_);
      output_ = nullptr;
      throw std::runtime_error(
              "cannot initialize trace CSV: " + std::string(std::strerror(saved_errno)));
    }
    try {
      worker_ = std::thread(&Writer::run, this);
    } catch (...) {
      std::fclose(output_);
      output_ = nullptr;
      throw;
    }
  }

  Writer(const Writer &) = delete;
  Writer & operator=(const Writer &) = delete;

  ~Writer() {close();}

  // Called from the point-cloud callback. It never writes to disk or waits for the writer.
  bool enqueue(const Row & source) noexcept
  {
    try {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || queue_.size() >= queue_capacity_) {
          queue_dropped_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
        Row row = source;
        row.trace_queue_dropped_total = queue_dropped_.load(std::memory_order_relaxed);
        queue_.push_back(row);
      }
      wake_.notify_one();
      return true;
    } catch (...) {
      queue_dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
  }

  void close() noexcept
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    if (worker_.joinable()) {
      try {
        worker_.join();
      } catch (...) {
        write_failed_.store(true, std::memory_order_relaxed);
      }
    }
    if (output_ != nullptr) {
      if (std::fclose(output_) != 0) {
        write_failed_.store(true, std::memory_order_relaxed);
      }
      output_ = nullptr;
    }
  }

  std::uint64_t queueDropped() const noexcept
  {
    return queue_dropped_.load(std::memory_order_relaxed);
  }

  bool writeFailed() const noexcept
  {
    return write_failed_.load(std::memory_order_relaxed);
  }

private:
  static bool isInside(
    const std::filesystem::path & parent, const std::filesystem::path & root)
  {
    auto root_part = root.begin();
    auto parent_part = parent.begin();
    for (; root_part != root.end(); ++root_part, ++parent_part) {
      if (parent_part == parent.end() || *parent_part != *root_part) {
        return false;
      }
    }
    return true;
  }

  template<typename T>
  static void appendOptional(std::ostringstream & stream, const std::optional<T> & value)
  {
    if (value) {
      stream << *value;
    }
  }

  void writeFrame(const Row & row)
  {
    std::ostringstream line;
    line << "frame," << row.frame_index << ',' << row.input_header_ns << ',';
    appendOptional(line, row.output_header_ns);
    line << ',' << row.callback_entry_mono_ns << ',';
    appendOptional(line, row.transform_complete_mono_ns);
    line << ',';
    appendOptional(line, row.publish_return_mono_ns);
    line << ',' << row.input_width << ',' << row.input_height << ',' << row.input_bytes << ',';
    appendOptional(line, row.output_width);
    line << ',';
    appendOptional(line, row.output_bytes);
    line << ',' << dropReasonName(row.drop_reason) << ',' << row.trace_queue_dropped_total << '\n';
    writeLine(line.str());
  }

  void writeLine(const std::string & line) noexcept
  {
    if (write_failed_.load(std::memory_order_relaxed)) {
      return;
    }
    if (std::fwrite(line.data(), 1, line.size(), output_) != line.size()) {
      write_failed_.store(true, std::memory_order_relaxed);
    }
  }

  void run() noexcept
  {
    try {
      auto last_flush = std::chrono::steady_clock::now();
      while (true) {
        std::deque<Row> batch;
        bool stop = false;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          wake_.wait_for(lock, std::chrono::seconds(1), [this] {
            return stopping_ || !queue_.empty();
          });
          batch.swap(queue_);
          stop = stopping_;
        }
        for (const auto & row : batch) {
          writeFrame(row);
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - last_flush >= std::chrono::seconds(1) || stop) {
          if (std::fflush(output_) != 0) {
            write_failed_.store(true, std::memory_order_relaxed);
          }
          last_flush = now;
        }
        if (stop) {
          break;
        }
      }
      std::ostringstream summary;
      summary << "summary";
      for (int i = 0; i < 12; ++i) {
        summary << ',';
      }
      summary << ',' << queueDropped() << '\n';
      writeLine(summary.str());
      if (std::fflush(output_) != 0) {
        write_failed_.store(true, std::memory_order_relaxed);
      }
    } catch (...) {
      write_failed_.store(true, std::memory_order_relaxed);
    }
  }

  const std::size_t queue_capacity_;
  FILE * output_{nullptr};
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Row> queue_;
  bool stopping_{false};
  std::atomic<std::uint64_t> queue_dropped_{0};
  std::atomic<bool> write_failed_{false};
};

}  // namespace b2w::repack_trace
