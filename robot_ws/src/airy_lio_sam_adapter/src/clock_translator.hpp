// ClockTranslator — repack 边界「时钟翻译」估计器（2026-10-12 离线计划）
//
// 原理（用户原话）：「你不需要知道朋友的手表每天快几秒。他每次打电话来
// （每一帧），你把他报的时间和你自己的表一对——差值就是偏移，每通电话
// 都新鲜测一次。他的表怎么漂，差值就怎么动，你跟着记就行。」
//
// 每帧测 offset_i = header戳(机载钟) − 到达时刻(本机钟)；滑动中位数跟踪
// （抗 ±5 ms 网络抖动离群）；启动未收满 kMinSamples 帧时透传原戳且不声称
// 收敛；连续 kJumpRun 帧偏离 >kJump 判为阶跃（App 对时/机载重启），清窗
// 重收敛。只平移 header 戳——帧内点间相对时间不动，deskew 不受影响。
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace b2w {

class ClockTranslator {
 public:
  struct Result {
    double stamp;    // 翻译后时间戳（= header − 当前偏移估计；未收敛=原戳）
    bool converged;  // 偏移估计是否已收敛
  };

  Result translate(double header, double arrival) {
    const double off = header - arrival;
    if (!window_.empty() && std::fabs(off - median()) > kJump) {
      if (++jump_run_ >= kJumpRun) {
        window_.clear();
        jump_run_ = 0;
      }
    } else {
      jump_run_ = 0;
    }
    window_.push_back(off);
    if (window_.size() > kWindow) window_.pop_front();
    if (window_.size() < kMinSamples) return {header, false};
    return {header - median(), true};
  }

 private:
  static constexpr std::size_t kWindow = 30;      // 10 Hz 点云 ≈ 3 s 窗
  static constexpr std::size_t kMinSamples = 21;  // 启动收敛帧数（≈2 s）
  static constexpr double kJump = 0.5;            // 单步跳变阈值（s）
  static constexpr int kJumpRun = 5;              // 连续帧数才判跳变（抗离群）

  double median() const {
    std::vector<double> v(window_.begin(), window_.end());
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  }

  std::deque<double> window_;
  int jump_run_ = 0;
};

}  // namespace b2w
