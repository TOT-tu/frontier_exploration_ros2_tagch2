#pragma once

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"
#include <algorithm>
#include <chrono>
#include <thread>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace frontier_exploration_ros2::detail
{
// Resolve exactly once per scan, including when a near-goal search visits many cells.
class LocalGrid
{
public:
  using Point = std::pair<double, double>;
  LocalGrid(
    const std::optional<OccupancyGrid2d> & grid, const std::string & source,
    const FrontierExplorerCoreCallbacks & cb, bool sync_active = false)
  : grid_(grid), source_(source)
  {
    if (!grid || !grid->valid()) {error_ = "LOCAL_GRID_MISSING"; return;}
    const auto & m = grid->map();
    const auto & i = m.info;
    frame_ = m.header.frame_id;
    stamp_ = ns(m.header.stamp);
    now_ = cb.now_ns ? cb.now_ns() : 0;
    if (source.empty() || frame_.empty() || !i.width || !i.height ||
      !std::isfinite(i.resolution) || i.resolution <= 0 ||
      !std::isfinite(i.origin.position.x) || !std::isfinite(i.origin.position.y) ||
      m.data.size() != static_cast<size_t>(i.width) * i.height ||
      !planar(i.origin.orientation))
    {
      error_ = "LOCAL_GRID_INVALID"; return;
    }
    origin_yaw_ = yaw(i.origin.orientation);
    // Only an already active FULL frontier can wait for one observed clock tick.
    // Never synthesize ROS time or change the grid/TF stamp. The node serializes
    // goal callbacks, so no second scheduler or pending cancellation is needed.
    constexpr int64_t max_lead_ns = 10000000;
    if (sync_active && now_ > 0 && stamp_ > now_ && stamp_ - now_ <= max_lead_ns) {
      using Clock = std::chrono::steady_clock;
      const auto start = Clock::now();
      const auto deadline = start + std::chrono::milliseconds(20);
      initial_now_ = now_;
      while (now_ < stamp_) {
        const auto previous = now_;
        now_ = cb.now_ns();
        const auto observed = Clock::now();
        waited_us_ = std::chrono::duration_cast<std::chrono::microseconds>(observed - start).count();
        if (now_ < previous) {error_ = "LOCAL_GRID_CLOCK_ROLLBACK"; return;}
        if (observed >= deadline) {error_ = "LOCAL_GRID_SYNC_TIMEOUT"; return;}
        if (now_ < stamp_) {
          std::this_thread::sleep_until(std::min(deadline, observed + std::chrono::milliseconds(1)));
        }
      }
    }
    if (stamp_ <= 0 || stamp_ > now_ || now_ - stamp_ > 1000000000LL) {
      error_ = "LOCAL_GRID_STALE_OR_FUTURE"; return;
    }
    if (source == frame_) {return;}
    if (!cb.lookup_grid_tf) {error_ = "LOCAL_TF_UNAVAILABLE"; return;}
    const auto tf = cb.lookup_grid_tf(frame_, source, stamp_);
    if (!tf) {error_ = "LOCAL_TF_UNAVAILABLE"; return;}
    tf_stamp_ = ns(tf->header.stamp);
    const auto & t = tf->transform;
    if (tf->header.frame_id != frame_ || tf->child_frame_id != source ||
      tf_stamp_ != stamp_ || !planar(t.rotation) ||
      !std::isfinite(t.translation.x) || !std::isfinite(t.translation.y))
    {
      error_ = "LOCAL_TF_INVALID"; return;
    }
    dx_ = t.translation.x;
    dy_ = t.translation.y;
    angle_ = yaw(t.rotation);
  }

  bool sync_attempted() const {return initial_now_ > 0;}

  // Outside a rolling map is distinct from a known free cell. Only the global
  // check may admit that endpoint. Invalid data inside the map must veto it.
  std::optional<std::string> veto(Point p, int threshold, std::ostream * audit = nullptr, bool * occupied = nullptr) const
  {
    if (audit) {
      *audit << std::setprecision(17) << " source=" << source_ << " target=" << frame_
             << " grid_ns=" << stamp_ << " now_ns=" << now_ << " tf_ns=" << tf_stamp_
             << " x=" << p.first << " y=" << p.second << " threshold=" << threshold;
    }
    if (audit && sync_attempted()) {
      *audit << " initial_now_ns=" << initial_now_ << " lead_ns=" << stamp_ - initial_now_
             << " wait_us=" << waited_us_;
    }
    if (!error_.empty()) {return error_;}
    const auto & i = grid_->map().info;
    const double x = dx_ + std::cos(angle_) * p.first - std::sin(angle_) * p.second;
    const double y = dy_ + std::sin(angle_) * p.first + std::cos(angle_) * p.second;
    const double u = x - i.origin.position.x, v = y - i.origin.position.y;
    const double col = (std::cos(origin_yaw_) * u + std::sin(origin_yaw_) * v) / i.resolution;
    const double row = (-std::sin(origin_yaw_) * u + std::cos(origin_yaw_) * v) / i.resolution;
    if (!std::isfinite(col) || !std::isfinite(row)) {return "LOCAL_POINT_INVALID";}
    if (audit) {
      *audit << " dx=" << dx_ << " dy=" << dy_ << " yaw=" << angle_
             << " local_x=" << x << " local_y=" << y << " origin_x=" << i.origin.position.x
             << " origin_y=" << i.origin.position.y << " origin_yaw=" << origin_yaw_
             << " resolution=" << i.resolution << " width=" << i.width << " height=" << i.height;
    }
    if (col < 0 || row < 0 || col >= i.width || row >= i.height) {
      if (audit) {*audit << " local=OUTSIDE";}
      return std::nullopt;
    }
    const int mx = static_cast<int>(col), my = static_cast<int>(row);
    const int cost = grid_->getCost(mx, my);
    if (audit) {*audit << " mx=" << mx << " my=" << my << " cost=" << cost;}
    if (cost < 0 || cost > 100) {return "LOCAL_COST_UNKNOWN_OR_INVALID";}
    if (cost >= threshold) {
      if (occupied) {*occupied = true;}
      return "Current frontier target is blocked in local costmap (cost=" +
             std::to_string(cost) + ")";
    }
    return std::nullopt;
  }

private:
  static int64_t ns(const builtin_interfaces::msg::Time & t)
  {
    return t.nanosec < 1000000000U ? t.sec * 1000000000LL + t.nanosec : -1;
  }
  static bool planar(const geometry_msgs::msg::Quaternion & q)
  {
    return std::abs(q.x) < 1e-6 && std::abs(q.y) < 1e-6 &&
           std::abs(q.z * q.z + q.w * q.w - 1) < 1e-5;
  }
  static double yaw(const geometry_msgs::msg::Quaternion & q)
  {
    return 2 * std::atan2(q.z, q.w);
  }
  std::optional<OccupancyGrid2d> grid_;
  std::string source_, frame_, error_;
  int64_t initial_now_{0}, waited_us_{0};
  int64_t stamp_{0}, now_{0}, tf_stamp_{0};
  double dx_{0}, dy_{0}, angle_{0}, origin_yaw_{0};
};
}  // namespace frontier_exploration_ros2::detail
