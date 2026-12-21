#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace frontier_exploration_ros2
{
// Per exploration session. Coordinates are dispatched endpoints in the global map.
class NoProgressMemory
{
public:
  using Point = std::pair<double, double>;

  void clear() {entries_.clear();}

  void remember(Point p, int64_t now)
  {
    if (!std::isfinite(p.first) || !std::isfinite(p.second)) {return;}
    prune(now);
    entries_.erase(std::remove_if(entries_.begin(), entries_.end(),
      [p](const Entry & e) {return near(p, e.point);}), entries_.end());
    if (entries_.size() == 4U) {entries_.erase(entries_.begin());}
    entries_.push_back({p, now});
  }

  bool contains(Point p, int64_t now)
  {
    prune(now);
    return std::any_of(entries_.begin(), entries_.end(),
      [p](const Entry & e) {return near(p, e.point);});
  }

private:
  struct Entry {Point point; int64_t stamp;};
  std::vector<Entry> entries_;
  static bool near(Point a, Point b)
  {
    return std::hypot(a.first - b.first, a.second - b.second) <= 0.05;
  }
  void prune(int64_t now)
  {
    entries_.erase(std::remove_if(entries_.begin(), entries_.end(),
      [now](const Entry & e) {
        return now < e.stamp || now - e.stamp >= 15'000'000'000LL;
      }), entries_.end());
  }
};
}  // namespace frontier_exploration_ros2
