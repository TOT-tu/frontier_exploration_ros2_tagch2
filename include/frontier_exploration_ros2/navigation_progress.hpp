#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

namespace frontier_exploration_ros2
{
// All timestamps use ROS time. A missing observation cannot prove a stall.
class NavigationProgress
{
public:
  struct Sample
  {
    int64_t stamp;
    double x, y, yaw;
    int recoveries;
  };

  bool update(int64_t now, double distance, const Sample & s)
  {
    if (requested_) {return false;}
    if (s.stamp <= 0 || now < s.stamp || now - s.stamp > 500000000 ||
      !std::isfinite(distance) || distance <= 0.0 || !std::isfinite(s.x) ||
      !std::isfinite(s.y) || !std::isfinite(s.yaw) || s.recoveries < 0)
    {
      anchor_.reset();
      return false;
    }
    if (!anchor_ || now < last_time_ || now - last_time_ > 1000000000 ||
      s.stamp < last_stamp_ || s.stamp - last_stamp_ > 1000000000 ||
      s.recoveries < anchor_->recoveries ||
      std::hypot(s.x - anchor_->x, s.y - anchor_->y) >= 0.05 ||
      std::abs(std::remainder(s.yaw - anchor_->yaw, 6.283185307179586)) >= 0.20 ||
      reference_ - distance >= 0.25)
    {
      anchor_ = s;
      since_ = now;
      reference_ = distance;
      recovery_start_.reset();
    } else if (s.recoveries > anchor_->recoveries) {
      // A recovery counter is not proof of movement. Grant one grace
      // interval per stationary period, even if recovery keeps cycling.
      if (!recovery_start_) {recovery_start_ = now;}
      anchor_->recoveries = s.recoveries;
    }
    last_time_ = now;
    last_stamp_ = s.stamp;
    requested_ = (!recovery_start_ || now - *recovery_start_ >= 5000000000LL) &&
      now - since_ >= 20000000000LL && s.stamp - anchor_->stamp >= 20000000000LL;
    return requested_;
  }

private:
  std::optional<Sample> anchor_;
  std::optional<int64_t> recovery_start_;
  int64_t since_{}, last_time_{}, last_stamp_{};
  double reference_{};
  bool requested_{};
};
}  // namespace frontier_exploration_ros2
