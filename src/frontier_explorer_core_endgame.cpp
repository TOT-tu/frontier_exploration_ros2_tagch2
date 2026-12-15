#include "frontier_exploration_ros2/frontier_explorer_core.hpp"
#include "frontier_explorer_core_detail.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>
#include <unordered_set>

namespace frontier_exploration_ros2 {
namespace {
int64_t stamp(const nav_msgs::msg::OccupancyGrid & g) {
  return int64_t(g.header.stamp.sec) * 1000000000LL + g.header.stamp.nanosec;
}
bool geometry_ok(const OccupancyGrid2d & m, const std::string & frame) {
  const auto & g = m.map(); const auto & i = g.info; const auto & q = i.origin.orientation;
  const double xmax = i.origin.position.x + double(i.width) * i.resolution;
  const double ymax = i.origin.position.y + double(i.height) * i.resolution;
  return g.header.frame_id == frame && i.width && i.height &&
    i.width < uint32_t(std::numeric_limits<int>::max() - 2) &&
    i.height < uint32_t(std::numeric_limits<int>::max() - 2) &&
    size_t(i.width) <= std::numeric_limits<size_t>::max() / i.height &&
    g.data.size() == size_t(i.width) * i.height && std::isfinite(i.resolution) && i.resolution > 0 &&
    std::isfinite(i.origin.position.x) && std::isfinite(i.origin.position.y) &&
    std::isfinite(i.origin.position.z) && std::abs(i.origin.position.z) < 1e-8 &&
    std::isfinite(xmax) && std::isfinite(ymax) &&
    xmax > i.origin.position.x && ymax > i.origin.position.y &&
    i.origin.position.x + i.resolution > i.origin.position.x &&
    i.origin.position.y + i.resolution > i.origin.position.y &&
    std::abs(q.x) < 1e-8 && std::abs(q.y) < 1e-8 && std::abs(q.z) < 1e-8 &&
    std::abs(q.w - 1) < 1e-8 && std::all_of(g.data.begin(), g.data.end(),
    [](int v) {return v >= -1 && v <= 100;});
}
bool pose_metadata_ok(const FrontierExplorerCoreCallbacks & cb,
  const std::string & frame, int64_t map_stamp, double max_gap) {
  const auto metadata = cb.get_current_pose_metadata ? cb.get_current_pose_metadata() :
    std::optional<FrontierRobotPoseMetadata>{};
  if (!metadata || metadata->frame_id != frame || metadata->timestamp_ns <= 0 ||
    metadata->source.empty()) {return false;}
  const double age = (cb.now_ns() - metadata->timestamp_ns) * 1e-9;
  return age >= 0 && age <= max_gap &&
    std::abs(double(map_stamp - metadata->timestamp_ns)) * 1e-9 <= max_gap;
}
bool pose_ok(const geometry_msgs::msg::Pose & p) {
  return std::isfinite(p.position.x) && std::isfinite(p.position.y);
}
struct WorldKnownDifference {
  double upper_m2{0};
  bool complete_known_cell_lost{false};
};
// Each grid is a disjoint partition of world-space rectangles. A current known
// cell can intersect only a bounded number of old cells at equal resolution.
// Sum the intersections with old known cells, then round the uncovered area
// *up*. This also handles sub-cell origins and map expansion without resampling.
WorldKnownDifference known_difference_upper(
  const OccupancyGrid2d & outer, const OccupancyGrid2d & inner) {
  const auto & a = outer.map().info; const auto & b = inner.map().info;
  const double r = a.resolution;
  WorldKnownDifference result;
  if (a.origin.position.x == b.origin.position.x &&
    a.origin.position.y == b.origin.position.y) {
    // Most SLAM updates keep geometry fixed. This exact-index path preserves
    // the previous O(N) result and avoids rectangle arithmetic on every map.
    for (int y = 0; y < int(a.height); ++y) {
      for (int x = 0; x < int(a.width); ++x) {
        if (outer.getCost(x, y) < 0) {continue;}
        if (x >= int(b.width) || y >= int(b.height) || inner.getCost(x, y) < 0) {
          result.upper_m2 += r * r;
          result.complete_known_cell_lost = true;
        }
      }
    }
    return result;
  }
  auto bounded = [](double value, uint32_t size) {
    return int(std::clamp(value, 0.0, double(size)));
  };
  for (int y = 0; y < int(a.height); ++y) {
    for (int x = 0; x < int(a.width); ++x) {
      if (outer.getCost(x, y) < 0) {continue;}
      const double x0 = a.origin.position.x + double(x) * r;
      const double y0 = a.origin.position.y + double(y) * r;
      const double x1 = x0 + r, y1 = y0 + r;
      const double cell_area = (x1 - x0) * (y1 - y0);
      // Equal-resolution rectangles intersect at most two cells per axis.
      // If rounding puts an infinitesimal sliver in a third cell, omitting its
      // overlap can only overestimate new area; it cannot lower the bound.
      const int bx0 = bounded(std::floor((x0 - b.origin.position.x) / r), b.width);
      const int by0 = bounded(std::floor((y0 - b.origin.position.y) / r), b.height);
      const int bx1 = std::min(bx0 + 2, int(b.width));
      const int by1 = std::min(by0 + 2, int(b.height));
      double overlap = 0;
      for (int j = by0; j < by1; ++j) {
        for (int i = bx0; i < bx1; ++i) {
          if (inner.getCost(i, j) < 0) {continue;}
          const double xx0 = b.origin.position.x + double(i) * r;
          const double yy0 = b.origin.position.y + double(j) * r;
          overlap += std::max(0.0, std::min(x1, xx0 + r) - std::max(x0, xx0)) *
            std::max(0.0, std::min(y1, yy0 + r) - std::max(y0, yy0));
        }
      }
      // 128 ulps of coordinate arithmetic per cell cover endpoint construction,
      // four intersections and their sum. The term is upward only, never a
      // tolerance that can erase positive progress. It is tiny at Bookstore scale.
      const double error = 128 * std::numeric_limits<double>::epsilon() *
        (1 + std::abs(x0) + std::abs(x1) + std::abs(y0) + std::abs(y1)) * r;
      const double uncovered = std::max(0.0, cell_area - overlap);
      if (uncovered > 0 || a.origin.position.x != b.origin.position.x ||
        a.origin.position.y != b.origin.position.y) {
        result.upper_m2 += std::min(cell_area, uncovered + error);
      }
      if (overlap <= error) {result.complete_known_cell_lost = true;}
    }
  }
  return result;
}
}

void FrontierExplorerCore::observe_endgame_progress(const OccupancyGrid2d & next) {
  if (!exploration_enabled || params.ours_endgame_policy_mode == "off") {return;}
  const auto pose = callbacks.get_current_pose(); const int64_t t = stamp(next.map());
  const double age = (callbacks.now_ns() - t) * 1e-9;
  auto reset = [&](const std::string & reason, double dt = 0, double ox = 0,
    double oy = 0, double moved = 0) {
    std::ostringstream record;
    const auto & info = next.map().info;
    record << std::setprecision(12) << std::boolalpha
      << "{\"schema\":\"tag_ch2_endgame_progress_reset_v1\",\"reason\":" << std::quoted(reason)
      << ",\"run_id\":" << std::quoted(params.tag_ch2_run_id)
      << ",\"session_id\":" << std::quoted(params.tag_ch2_candidate_export_session_id)
      << ",\"map_generation\":" << (map_generation + 1)
      << ",\"map_file\":\"ours_endgame_reset_map_" << (map_generation + 1) << ".json\""
      << ",\"map_stamp_ns\":" << t << ",\"now_ns\":" << callbacks.now_ns()
      << ",\"previous_map_stamp_ns\":" << (endgame_previous_map_ ? stamp(endgame_previous_map_->map()) : 0)
      << ",\"previous_samples\":" << endgame_progress_.size()
      << ",\"previous_window_s\":" <<
      (endgame_progress_.size() >= 2 ? (endgame_progress_.back().stamp - endgame_progress_.front().stamp) * 1e-9 : 0)
      << ",\"frame\":" << std::quoted(next.map().header.frame_id)
      << ",\"width\":" << info.width << ",\"height\":" << info.height
      << ",\"resolution_m\":" << info.resolution
      << ",\"origin_x\":" << info.origin.position.x << ",\"origin_y\":" << info.origin.position.y
      << ",\"dt_s\":" << dt << ",\"origin_delta_cells_x\":" << ox
      << ",\"origin_delta_cells_y\":" << oy << ",\"motion_delta_m\":" << moved << '}';
    if (callbacks.on_endgame_progress_reset) {
      callbacks.on_endgame_progress_reset(record.str(), next.map());
    }
    endgame_progress_.clear(); endgame_previous_map_.reset();
    endgame_previous_pose_.reset(); endgame_motion_ = 0; endgame_new_known_ = 0;};
  if (!geometry_ok(next, params.global_frame)) {reset("MAP_GEOMETRY_OR_FRAME_INVALID"); return;}
  if (!pose || !pose_ok(*pose)) {reset("POSE_MISSING_OR_INVALID"); return;}
  if (t <= 0) {reset("MAP_STAMP_INVALID"); return;}
  if (age < 0) {reset("MAP_STAMP_IN_FUTURE"); return;}
  if (age > params.ours_endgame_max_map_gap_s) {reset("MAP_STALE"); return;}
  if (!pose_metadata_ok(callbacks, params.global_frame, t, params.ours_endgame_max_map_gap_s)) {
    reset("TF_MISSING_STALE_OR_WRONG_FRAME"); return;
  }
  double discovered = 0, moved = 0;
  bool continuous = endgame_previous_map_ && endgame_previous_pose_ && !endgame_progress_.empty();
  if (continuous) {
    const auto & prev = *endgame_previous_map_; const auto & a = prev.map().info;
    const auto & b = next.map().info;
    const double dt = (t - endgame_progress_.back().stamp) * 1e-9;
    const double ox = (b.origin.position.x - a.origin.position.x) / a.resolution;
    const double oy = (b.origin.position.y - a.origin.position.y) / a.resolution;
    moved = std::hypot(pose->position.x - endgame_previous_pose_->position.x,
      pose->position.y - endgame_previous_pose_->position.y);
    std::string reason;
    if (dt <= 0) {reason = "MAP_STAMP_NON_MONOTONIC";}
    else if (dt > params.ours_endgame_max_map_gap_s) {reason = "MAP_MESSAGE_GAP";}
    else if (std::abs(a.resolution - b.resolution) >= 1e-9) {reason = "MAP_RESOLUTION_CHANGED";}
    else if (moved > params.max_linear_speed_vmax * dt + 0.5) {
      reason = "POSE_MOTION_DISCONTINUITY";
    }
    else {
      const double r = a.resolution;
      const double xmin = a.origin.position.x, ymin = a.origin.position.y;
      const double xmax = xmin + double(a.width) * r, ymax = ymin + double(a.height) * r;
      const double nxmin = b.origin.position.x, nymin = b.origin.position.y;
      const double nxmax = nxmin + double(b.width) * r;
      const double nymax = nymin + double(b.height) * r;
      // A sub-cell border trim can follow a changed origin. Larger loss of the
      // source extent cannot be treated as a continuous observation window.
      if (!std::isfinite(xmax) || !std::isfinite(ymax) || !std::isfinite(nxmax) ||
        !std::isfinite(nymax) || nxmin > xmin + r || nymin > ymin + r ||
        nxmax < xmax - r || nymax < ymax - r) {
        reason = "MAP_CONTRACTION_OR_SOURCE_LOSS";
      }
    }
    continuous = reason.empty();
    if (continuous) {
      const auto comparison_started = std::chrono::steady_clock::now();
      const auto gain = known_difference_upper(next, prev);
      const auto loss = known_difference_upper(prev, next);
      const auto comparison_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - comparison_started).count();
      if (loss.complete_known_cell_lost || !std::isfinite(gain.upper_m2) ||
        !std::isfinite(loss.upper_m2)) {
        continuous = false; reason = "KNOWN_CELL_REVERTED_TO_UNKNOWN";
      } else {
        // Apparent loss from fractional regridding is charged as progress. It
        // can only make low-progress termination harder, never easier.
        discovered = gain.upper_m2 + loss.upper_m2;
        if (callbacks.on_endgame_progress_observation) {
          std::ostringstream out; out << std::setprecision(12) << std::boolalpha
            << "{\"schema\":\"tag_ch2_world_progress_observation_v1\",\"run_id\":"
            << std::quoted(params.tag_ch2_run_id)
            << ",\"map_generation\":" << (map_generation + 1)
            << ",\"map_stamp_ns\":" << t
            << ",\"origin_delta_cells_x\":" << ox
            << ",\"origin_delta_cells_y\":" << oy
            << ",\"world_new_known_upper_m2\":" << gain.upper_m2
            << ",\"world_known_loss_upper_m2\":" << loss.upper_m2
            << ",\"conservative_progress_m2\":" << discovered
            << ",\"comparison_us\":" << comparison_us
            << ",\"map_cells\":" << size_t(b.width) * b.height
            << ",\"motion_delta_m\":" << moved
            << ",\"dt_s\":" << dt << '}';
          callbacks.on_endgame_progress_observation(out.str());
        }
      }
    }
    if (!continuous) {reset(reason, dt, ox, oy, moved); discovered = 0; moved = 0;}
  }
  endgame_motion_ += moved; endgame_new_known_ += discovered;
  endgame_progress_.push_back({t, endgame_motion_, endgame_new_known_});
  while (endgame_progress_.size() > 2 &&
    (t - endgame_progress_[1].stamp) * 1e-9 >= params.ours_endgame_progress_window_s) {
    endgame_progress_.pop_front();
  }
  // A pathological high-rate source may exhaust this bound: discard evidence, never stop.
  if (endgame_progress_.size() > 256) {reset("PROGRESS_SAMPLE_LIMIT"); return;}
  endgame_previous_map_ = next; endgame_previous_pose_ = pose;
}

bool FrontierExplorerCore::evaluate_ours_endgame(
  const geometry_msgs::msg::Pose & pose, const FrontierSequence & candidates) {
  if (params.ours_endgame_policy_mode == "off") {return false;}
  // Recheck identity and transport state at the final intervention boundary.
  if (params.tag_ch2_decision_mode != "tag_ch2_refinement" ||
    (params.tag_ch2_selection_strategy != "two_stage_ours" &&
    params.tag_ch2_selection_strategy.rfind("FULL_PLANCOST_", 0) != 0) || goal_in_progress ||
    cancel_request_in_progress || ours_endgame_action_uncertain_ ||
    goal_state != GoalLifecycleState::IDLE || goal_handle ||
    tag_ch2_waiting_decision_ || tag_ch2_recovery_waiting_) {return false;}
  const bool A = !candidates.empty() && int(candidates.size()) <= params.ours_endgame_max_candidates;
  bool trusted = map && costmap && pose_ok(pose) && geometry_ok(*map, params.global_frame) &&
    geometry_ok(*costmap, params.global_frame);
  trusted = trusted && pose_metadata_ok(callbacks, params.global_frame,
    map ? stamp(map->map()) : 0, params.ours_endgame_max_map_gap_s);
  if (trusted) {
    for (const auto * g : {&map->map(), &costmap->map()}) {
      const double age = (callbacks.now_ns() - stamp(*g)) * 1e-9;
      trusted = trusted && stamp(*g) > 0 && age >= 0 && age <= params.ours_endgame_max_map_gap_s;
    }
  }
  double window = 0, motion = 0, discovered = 0;
  if (endgame_progress_.size() >= 2) {
    const auto & a = endgame_progress_.front(); const auto & b = endgame_progress_.back();
    window = (b.stamp - a.stamp) * 1e-9; motion = b.motion - a.motion;
    discovered = b.new_known - a.new_known;
  }
  const bool progress_valid = trusted && endgame_previous_map_ &&
    stamp(endgame_previous_map_->map()) == stamp(map->map()) &&
    int(endgame_progress_.size()) >= params.ours_endgame_min_progress_samples &&
    window >= params.ours_endgame_progress_window_s && motion >= params.ours_endgame_min_motion_m;
  const bool D = progress_valid && discovered <= params.ours_endgame_max_new_known_m2;
  bool B = A && trusted, C = B, E = B;
  bool candidate_evidence_valid = trusted;
  std::string unknown_status = A ? "BOUNDED" : "NOT_EVALUATED_MANY_CANDIDATES";
  double unknown_area = 0; int operations = 0;
  std::unordered_set<size_t> seen;
  std::ostringstream cs; cs << std::setprecision(12) << '[';
  for (size_t k = 0; k < candidates.size(); ++k) {
    const auto & f = candidates[k]; const auto target = frontier_position(f);
    const double distance = std::hypot(target.first - pose.position.x, target.second - pose.position.y);
    std::optional<double> gain; std::optional<int> endpoint;
    std::optional<std::pair<double, double>> gain_observation;
    std::string gain_status = "NOT_AVAILABLE";
    std::string potential = "NOT_EVALUATED";
    if (A && trusted) {
      int cx, cy;
      if (costmap->worldToMapNoThrow(target.first, target.second, cx, cy)) {
        endpoint = costmap->getCost(cx, cy);
      }
      const auto ref = frontier_reference_point(f);
      int gx = 0, gy = 0;
      // The navigation goal comes from the optimized Decision Map. It may be
      // unknown in the raw Occupancy/Global Costmap; never certify that goal
      // as an observation pose by converting -1 to free.
      if (f.visible_reveal_bounds &&
        map->worldToMapNoThrow(target.first, target.second, gx, gy)) {
        const int radius = std::min(10, std::max(1, int(std::ceil(
          0.30 / double(map->map().info.resolution)))));
        const auto bounds = *f.visible_reveal_bounds;
        for (int y = std::max(bounds.min_y, gy - radius);
          y <= std::min(bounds.max_y, gy + radius); ++y) {
          for (int x = std::max(bounds.min_x, gx - radius);
            x <= std::min(bounds.max_x, gx + radius); ++x) {
            if (x < 0 || y < 0 || x >= map->getSizeX() || y >= map->getSizeY() ||
              map->getCost(x, y) != 0) {continue;}
            const auto point = map->mapToWorld(x, y);
            if (std::hypot(point.first - target.first, point.second - target.second) > 0.30) {
              continue;
            }
            int cost_x = 0, cost_y = 0;
            if (!costmap->worldToMapNoThrow(point.first, point.second, cost_x, cost_y)) {continue;}
            const int observation_cost = costmap->getCost(cost_x, cost_y);
            if (observation_cost < 0 || observation_cost >= params.occ_threshold) {continue;}
            geometry_msgs::msg::Pose sensor;
            sensor.position.x = point.first; sensor.position.y = point.second;
            sensor.orientation = detail::quaternion_from_yaw(
              std::atan2(ref.second - point.second, ref.first - point.first) +
              params.goal_preemption_lidar_yaw_offset_deg * detail::kPi / 180.0);
            const auto v = compute_visible_reveal_gain(sensor, *map, *costmap, std::nullopt,
              params.goal_preemption_lidar_range_m, params.goal_preemption_lidar_fov_deg,
              params.goal_preemption_lidar_ray_step_deg, f.visible_reveal_bounds);
            if (v && std::isfinite(v->visible_reveal_length_m) &&
              (!gain || v->visible_reveal_length_m > *gain)) {
              gain = v->visible_reveal_length_m; gain_observation = point;
            }
          }
        }
        if (gain) {
          gain_status = map->getCost(gx, gy) == 0 && endpoint && *endpoint >= 0 &&
            *endpoint < params.occ_threshold &&
            std::hypot(gain_observation->first - target.first,
            gain_observation->second - target.second) <= double(map->map().info.resolution) ?
            "KNOWN_FREE_GOAL_NEARBY_ESTIMATE" : "ALTERNATE_KNOWN_FREE_OBSERVATION_ESTIMATE";
        }
      }
      candidate_evidence_valid = candidate_evidence_valid && gain.has_value();
      B = B && gain && *gain <= params.ours_endgame_max_reveal_m;
      C = C && gain &&
        distance >= params.ours_endgame_min_distance_m &&
        distance / std::max(gain.value_or(0), double(map->map().info.resolution)) >=
        params.ours_endgame_min_distance_gain_ratio;
      // Bounds include the entire source cluster; all enclosed unknown cells seed an
      // 8-connected flood. Extra seeds are conservative; missing bounds never certify.
      bool finite = f.visible_reveal_bounds.has_value(); bool seeded = false;
      potential = "BOUNDED_SMALL";
      if (finite) {
        const auto b = *f.visible_reveal_bounds;
        const int w = map->getSizeX(), h = map->getSizeY();
        finite = b.min_x >= 0 && b.min_y >= 0 && b.max_x < w && b.max_y < h &&
          b.min_x <= b.max_x && b.min_y <= b.max_y &&
          f.center_cell.first >= b.min_x && f.center_cell.first <= b.max_x &&
          f.center_cell.second >= b.min_y && f.center_cell.second <= b.max_y;
        std::queue<std::pair<int,int>> q;
        auto seed = [&](int x, int y) {
          if (x >= 0 && y >= 0 && x < w && y < h && map->getCost(x,y) < 0) {
            seeded = true; size_t key = size_t(y)*w+x;
            if (seen.insert(key).second) {q.push({x,y});}
          }
        };
        for (int y = b.min_y - 1; finite && y <= b.max_y + 1; ++y) {
          for (int x = b.min_x - 1; x <= b.max_x + 1; ++x) {
            if (++operations > params.ours_endgame_max_flood_cells) {
              finite = false; potential = "SEARCH_BOUND_EXCEEDED"; break;
            }
            seed(x,y);
          }
        }
        while (finite && !q.empty()) {
          auto [x,y] = q.front(); q.pop();
          unknown_area += double(map->map().info.resolution)*map->map().info.resolution;
          if (++operations > params.ours_endgame_max_flood_cells) {
            finite = false; potential = "SEARCH_BOUND_EXCEEDED"; break;
          }
          if (x == 0 || y == 0 || x == w-1 || y == h-1) {
            finite = false; potential = "TOUCHES_MAP_BORDER"; break;
          }
          if (unknown_area > params.ours_endgame_max_unknown_m2) {
            finite = false; potential = "LARGE_UNKNOWN_COMPONENT"; break;
          }
          for (int dy=-1; dy<=1; ++dy) {for(int dx=-1; dx<=1; ++dx) {seed(x+dx,y+dy);}}
        }
      }
      if (!seeded) {finite = false; potential = "UNKNOWN_BINDING_NOT_AVAILABLE";}
      E = E && finite;
      if (!finite) {unknown_status = potential;}
    }
    if (k) {cs << ',';}
    cs << "{\"source_index\":" << k << ",\"size_cells\":" << f.size
       << ",\"x\":" << target.first << ",\"y\":" << target.second
       << ",\"visible_reveal_bounds\":";
    if (f.visible_reveal_bounds) {
      const auto b = *f.visible_reveal_bounds;
      cs << '[' << b.min_x << ',' << b.min_y << ',' << b.max_x << ',' << b.max_y << ']';
    } else {cs << "null";}
    cs << ",\"center_cell_x\":" << f.center_cell.first << ",\"center_cell_y\":" << f.center_cell.second
       << ",\"centroid_x\":" << f.centroid.first << ",\"centroid_y\":" << f.centroid.second
       << ",\"euclidean_distance_m\":" << distance << ",\"planner_cost_status\":\"NOT_AVAILABLE\""
       << ",\"global_endpoint_cost\":" << (endpoint ? std::to_string(*endpoint) : "null")
       << ",\"predicted_visible_reveal_m\":" << (gain ? std::to_string(*gain) : "null")
       << ",\"gain_observation_x\":" << (gain_observation ? std::to_string(gain_observation->first) : "null")
       << ",\"gain_observation_y\":" << (gain_observation ? std::to_string(gain_observation->second) : "null")
       << ",\"gain_status\":\"" << gain_status
       << "\",\"unknown_status\":\"" << potential << "\"}";
  }
  cs << ']';
  const bool eligible = A && B && C && D && E;
  const std::string reason = eligible ? "SATISFICING_STOP_ELIGIBLE" :
    (!trusted || (A && (!progress_valid || !candidate_evidence_valid)) ? "ENDGAME_EVIDENCE_INSUFFICIENT" : "CONTINUE_EXPLORATION");
  std::ostringstream out; out << std::setprecision(12) << std::boolalpha
    << "{\"schema\":\"tag_ch2_endgame_evaluation_v1\",\"mode\":" << std::quoted(params.ours_endgame_policy_mode)
    << ",\"session_id\":" << std::quoted(params.tag_ch2_candidate_export_session_id)
    << ",\"run_id\":" << std::quoted(params.tag_ch2_run_id)
    << ",\"candidate_batch_id\":" << (candidate_export_next_batch_id - 1)
    << ",\"prospective_decision_id\":" << (tag_ch2_decision_sequence_ + 1)
    << ",\"sim_time_ns\":" << callbacks.now_ns() << ",\"map_generation\":" << map_generation
    << ",\"frozen_map_file\":\"ours_endgame_map_" << map_generation << ".json\""
    << ",\"map_stamp_ns\":" << (map ? stamp(map->map()) : 0)
    << ",\"costmap_generation\":" << costmap_generation
    << ",\"costmap_stamp_ns\":" << (costmap ? stamp(costmap->map()) : 0)
    << ",\"global_frame\":" << std::quoted(params.global_frame)
    << ",\"map_width\":" << (map ? map->map().info.width : 0)
    << ",\"map_height\":" << (map ? map->map().info.height : 0)
    << ",\"resolution_m\":" << (map ? map->map().info.resolution : 0)
    << ",\"map_origin_x\":" << (map ? map->map().info.origin.position.x : 0)
    << ",\"map_origin_y\":" << (map ? map->map().info.origin.position.y : 0)
    << ",\"pose_yaw_rad\":" << detail::yaw_from_quaternion(pose.orientation)
    << ",\"pose_x\":" << pose.position.x << ",\"pose_y\":" << pose.position.y
    << ",\"N_frontier\":" << candidates.size() << ",\"A\":" << A << ",\"B\":" << B
    << ",\"C\":" << C << ",\"D\":" << D << ",\"E\":" << E
    << ",\"progress_samples\":" << endgame_progress_.size() << ",\"window_s\":" << window
    << ",\"motion_m\":" << motion << ",\"new_known_m2\":" << discovered
    << ",\"unknown_area_lower_bound_m2\":" << unknown_area << ",\"flood_operations\":" << operations
    << ",\"unknown_status\":" << std::quoted(unknown_status) << ",\"reason\":" << std::quoted(reason)
    << ",\"eligible\":" << eligible << ",\"candidates\":" << cs.str() << '}';
  if (callbacks.on_endgame_evaluation) {callbacks.on_endgame_evaluation(out.str());}
  callbacks.log_info("OURS_ENDGAME_EVALUATION " + out.str());
  if (!eligible || params.ours_endgame_policy_mode != "active") {return false;}
  // Satisficing success requires a real return action, not a proximity shortcut.
  if (!params.return_to_start_on_complete || !start_pose ||
    is_pose_within_xy_tolerance(pose, start_pose->pose)) {return false;}
  ours_satisficing_stop_latched_ = true;
  if (callbacks.on_ours_satisficing_stop) {callbacks.on_ours_satisficing_stop();}
  callbacks.log_info("OURS_SATISFICING_STOP");
  request_completion_return(pose);
  return true;
}
}  // namespace frontier_exploration_ros2
