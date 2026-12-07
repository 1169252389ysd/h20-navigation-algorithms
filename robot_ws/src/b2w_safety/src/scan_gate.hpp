#pragma once
#include <algorithm>
#include <cstdint>
#include <string>

// Pure state machine: steady seconds drive deadlines; ROS time only measures
// header freshness. Burst delivery cannot count as a stable recovery interval.
class ScanGate {
public:
  double pause_sec{0.25}, timeout_sec{0.6}, max_age_sec{0.35}, future_sec{0.1};
  int recovery_samples{3};
  double recovery_span_sec{0.2};
  bool require_resume{true};

  void latch(const std::string & reason) {
    if (latched_) { return; }
    latched_ = true; open_ = false; reason_ = reason;
  }
  void update(double steady, double ros) {
    if (!seen_ || latched_) { return; }
    const double gap = steady - received_;
    // A frozen/backwards ROS clock must not freeze an already accepted scan's age.
    const double age = std::max(ros - stamp_sec_, accepted_age_ + gap);
    if (gap > timeout_sec || (max_age_sec > 0.0 && age > timeout_sec)) {
      latch("scan_timeout"); return;
    }
    const bool stale_header = max_age_sec > 0.0 &&
      (age > max_age_sec || ros - stamp_sec_ < -future_sec);
    const bool stale_arrival = pause_sec > 0.0 && gap > pause_sec;
    if (stale_header || stale_arrival) {
      if (open_ || count_ > 0) { count_ = 0; }
      open_ = false;
      reason_ = stale_header ? "scan_header_stale" : "scan_arrival_gap";
    }
  }
  bool accept(double steady, double ros, std::int64_t stamp_ns) {
    update(steady, ros); // A late frame cannot erase a hard outage.
    const double stamp = static_cast<double>(stamp_ns) / 1e9;
    const double age = ros - stamp;
    if (latched_ || stamp_ns <= 0 || (seen_ && stamp_ns <= stamp_ns_) ||
        (max_age_sec > 0.0 && (age > max_age_sec || age < -future_sec))) {
      return false;
    }
    received_ = steady; stamp_sec_ = stamp; stamp_ns_ = stamp_ns;
    accepted_age_ = std::max(0.0, age); seen_ = true;
    if (open_) { return true; }
    // Recovery uses genuinely fresh data, not a burst of almost-expired frames.
    const double recovery_age = std::min(max_age_sec, 0.2);
    if (max_age_sec > 0.0 && age > recovery_age) {
      count_ = 0; reason_ = "waiting_fresh_scan"; return true;
    }
    if (count_ == 0) { recovery_begin_ = steady; }
    ++count_;
    reason_ = "stabilizing_scan";
    if (stable(steady)) {
      if (!ever_open_ || !require_resume) {
        open_ = true; ever_open_ = true; reason_ = "ok";
      } else { reason_ = "resume_required"; }
    }
    return true;
  }
  bool resume(double steady, double ros) {
    update(steady, ros);
    if (latched_ || open_ || !stable(steady) || reason_ != "resume_required") {
      return false;
    }
    open_ = true; ever_open_ = true; reason_ = "ok"; return true;
  }
  bool ready() const { return open_ && !latched_; }
  bool latched() const { return latched_; }
  bool seen() const { return seen_; }
  std::string state() const {
    if (latched_) { return "latched:" + reason_; }
    if (open_) { return "ready:ok"; }
    if (!seen_) { return "waiting_scan:no_valid_scan"; }
    if (reason_ == "resume_required") { return "waiting_resume:" + reason_; }
    if (count_ > 0) { return "recovering:" + reason_; }
    return "paused:" + reason_;
  }
private:
  bool stable(double now) const {
    return count_ >= recovery_samples && now - recovery_begin_ >= recovery_span_sec;
  }
  bool seen_{false}, open_{false}, ever_open_{false}, latched_{false};
  int count_{0};
  double received_{0}, stamp_sec_{0}, accepted_age_{0}, recovery_begin_{0};
  std::int64_t stamp_ns_{0};
  std::string reason_{"no_valid_scan"};
};
