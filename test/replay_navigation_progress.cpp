#include <iostream>
#include <map>
#include "frontier_exploration_ros2/navigation_progress.hpp"

int main()
{
  using frontier_exploration_ros2::NavigationProgress;
  std::map<int, NavigationProgress> trackers;
  int id, alerts = 0;
  int64_t now;
  double d;
  NavigationProgress::Sample s;
  while (std::cin >> id >> now >> d >> s.stamp >> s.x >> s.y >> s.yaw >> s.recoveries) {
    if (trackers[id].update(now, d, s)) {
      std::cout << "dispatch=" << id << " alert_ns=" << now << std::endl;
      if (id != 4) {return 1;}
      ++alerts;
    }
  }
  std::cout << "goals=" << trackers.size() << " alerts=" << alerts << std::endl;
  return !std::cin.eof() || alerts != 1 || trackers.size() != 10;
}
