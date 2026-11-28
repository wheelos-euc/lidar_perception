#include "modules/costmap/costmap.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace perception {
namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

LiteCostmap2D::LiteCostmap2D(const CostmapConfig& config) : cfg_(config) {
  if (!std::isfinite(cfg_.resolution) || cfg_.resolution <= 0 ||
      cfg_.size_x <= 0 || cfg_.size_y <= 0 || cfg_.angle_bins <= 0 ||
      cfg_.size_x > std::numeric_limits<int>::max() / cfg_.size_y ||
      !std::isfinite(cfg_.min_obstacle_height) ||
      !std::isfinite(cfg_.max_obstacle_height) ||
      cfg_.min_obstacle_height > cfg_.max_obstacle_height ||
      !std::isfinite(cfg_.obstacle_max_range) || cfg_.obstacle_max_range <= 0 ||
      !std::isfinite(cfg_.raytrace_max_range) || cfg_.raytrace_max_range <= 0 ||
      !std::isfinite(cfg_.inscribed_radius) || cfg_.inscribed_radius < 0 ||
      !std::isfinite(cfg_.inflation_radius) || cfg_.inflation_radius < 0 ||
      !std::isfinite(cfg_.cost_scaling_factor) ||
      cfg_.cost_scaling_factor < 0 ||
      cfg_.free_threshold >= cfg_.occupied_threshold ||
      cfg_.occupied_threshold > 100 ||
      cfg_.inflation_radius / cfg_.resolution >
          std::numeric_limits<int>::max() / 4 ||
      cfg_.inscribed_radius / cfg_.resolution >
          std::numeric_limits<int>::max() / 4) {
    throw std::invalid_argument("invalid costmap configuration");
  }
  const int count = cfg_.size_x * cfg_.size_y;
  log_odds_grid_.assign(count, 50);
  master_costmap_.assign(count, NO_INFORMATION);
  inflation_costmap_.resize(count);
  observations_.resize(count);
  origin_x_ = -0.5 * cfg_.size_x * cfg_.resolution;
  origin_y_ = -0.5 * cfg_.size_y * cfg_.resolution;
  precomputeInflationLUT();
}

void LiteCostmap2D::reset() {
  std::fill(log_odds_grid_.begin(), log_odds_grid_.end(), 50);
  std::fill(master_costmap_.begin(), master_costmap_.end(), NO_INFORMATION);
  std::fill(inflation_costmap_.begin(), inflation_costmap_.end(), FREE_SPACE);
  std::fill(observations_.begin(), observations_.end(), 0);
  virtual_scan_.clear();
  origin_x_ = -0.5 * cfg_.size_x * cfg_.resolution;
  origin_y_ = -0.5 * cfg_.size_y * cfg_.resolution;
}

void LiteCostmap2D::update(const Pose2D& pose,
                           const std::vector<Point3D>& cloud,
                           const std::vector<ClearingRay>& clearing_rays,
                           const SensorOrigin2D& sensor_in_base) {
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.yaw) || !std::isfinite(sensor_in_base.x) ||
      !std::isfinite(sensor_in_base.y)) {
    throw std::invalid_argument("non-finite robot pose or sensor origin");
  }
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const double sensor_x = pose.x + c * sensor_in_base.x - s * sensor_in_base.y;
  const double sensor_y = pose.y + s * sensor_in_base.x + c * sensor_in_base.y;
  updateOrigin(pose.x - 0.5 * cfg_.size_x * cfg_.resolution,
               pose.y - 0.5 * cfg_.size_y * cfg_.resolution, sensor_x,
               sensor_y);
  compressPointCloudToVirtualScan(cloud, clearing_rays, sensor_in_base);
  raytraceAndMarkObstacles(pose, sensor_x, sensor_y);
  clearRobotFootprint(pose, true);
  inflateCostmap();
  clearRobotFootprint(pose, false);
}

bool LiteCostmap2D::worldToMap(double wx, double wy, int& mx, int& my) const {
  if (!std::isfinite(wx) || !std::isfinite(wy) || wx < origin_x_ ||
      wy < origin_y_ || wx >= origin_x_ + cfg_.size_x * cfg_.resolution ||
      wy >= origin_y_ + cfg_.size_y * cfg_.resolution) {
    return false;
  }
  mx = std::min(static_cast<int>((wx - origin_x_) / cfg_.resolution),
                cfg_.size_x - 1);
  my = std::min(static_cast<int>((wy - origin_y_) / cfg_.resolution),
                cfg_.size_y - 1);
  return mx >= 0 && mx < cfg_.size_x && my >= 0 && my < cfg_.size_y;
}

void LiteCostmap2D::mapToWorld(int mx, int my, double& wx, double& wy) const {
  wx = origin_x_ + (mx + 0.5) * cfg_.resolution;
  wy = origin_y_ + (my + 0.5) * cfg_.resolution;
}

uint8_t LiteCostmap2D::getCost(int mx, int my) const {
  if (mx < 0 || mx >= cfg_.size_x || my < 0 || my >= cfg_.size_y) {
    throw std::out_of_range("costmap cell outside map");
  }
  return master_costmap_[my * cfg_.size_x + mx];
}

void LiteCostmap2D::precomputeInflationLUT() {
  const int radius =
      static_cast<int>(std::ceil(cfg_.inflation_radius / cfg_.resolution));
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const double dist = std::hypot(dx, dy) * cfg_.resolution;
      if (dist > cfg_.inflation_radius) continue;
      uint8_t cost = LETHAL_OBSTACLE;
      if (dx != 0 || dy != 0) {
        cost = dist <= cfg_.inscribed_radius
                   ? INSCRIBED_INFLATED_OBSTACLE
                   : static_cast<uint8_t>(
                         (INSCRIBED_INFLATED_OBSTACLE - 1) *
                         std::exp(-cfg_.cost_scaling_factor *
                                  (dist - cfg_.inscribed_radius)));
      }
      if (cost != FREE_SPACE) inflation_lut_.push_back({dx, dy, cost});
    }
  }
}

void LiteCostmap2D::updateOrigin(double x, double y, double sensor_x,
                                 double sensor_y) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(sensor_x) ||
      !std::isfinite(sensor_y)) {
    throw std::invalid_argument("non-finite map or sensor position");
  }
  const double shift_x = (x - origin_x_) / cfg_.resolution;
  const double shift_y = (y - origin_y_) / cfg_.resolution;
  const bool no_overlap =
      std::abs(shift_x) >= cfg_.size_x || std::abs(shift_y) >= cfg_.size_y;
  const int dx = no_overlap ? 0 : static_cast<int>(shift_x);
  const int dy = no_overlap ? 0 : static_cast<int>(shift_y);
  const double next_x = no_overlap ? x : origin_x_ + dx * cfg_.resolution;
  const double next_y = no_overlap ? y : origin_y_ + dy * cfg_.resolution;
  if (sensor_x < next_x || sensor_x >= next_x + cfg_.size_x * cfg_.resolution ||
      sensor_y < next_y || sensor_y >= next_y + cfg_.size_y * cfg_.resolution) {
    throw std::invalid_argument("sensor origin outside rolling window");
  }
  if (no_overlap) {
    origin_x_ = x;
    origin_y_ = y;
    std::fill(log_odds_grid_.begin(), log_odds_grid_.end(), 50);
    return;
  }
  if (dx == 0 && dy == 0) return;
  origin_x_ = next_x;
  origin_y_ = next_y;
  std::vector<uint8_t> next(log_odds_grid_.size(), 50);
  for (int y_idx = 0; y_idx < cfg_.size_y; ++y_idx) {
    const int old_y = y_idx + dy;
    if (old_y < 0 || old_y >= cfg_.size_y) continue;
    for (int x_idx = 0; x_idx < cfg_.size_x; ++x_idx) {
      const int old_x = x_idx + dx;
      if (old_x >= 0 && old_x < cfg_.size_x) {
        next[y_idx * cfg_.size_x + x_idx] =
            log_odds_grid_[old_y * cfg_.size_x + old_x];
      }
    }
  }
  log_odds_grid_.swap(next);
}

void LiteCostmap2D::compressPointCloudToVirtualScan(
    const std::vector<Point3D>& cloud,
    const std::vector<ClearingRay>& clearing_rays,
    const SensorOrigin2D& sensor_in_base) {
  virtual_scan_.assign(cfg_.angle_bins,
                       {std::numeric_limits<double>::infinity(), 0.0, false});
  const double step = 2.0 * kPi / cfg_.angle_bins;
  auto binFor = [&](double angle) {
    return std::clamp(static_cast<int>((angle + kPi) / step), 0,
                      cfg_.angle_bins - 1);
  };
  for (const auto& pt : cloud) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z) ||
        pt.z < cfg_.min_obstacle_height || pt.z > cfg_.max_obstacle_height) {
      continue;
    }
    const double dx = pt.x - sensor_in_base.x;
    const double dy = pt.y - sensor_in_base.y;
    const double range = std::hypot(dx, dy);
    if (range < 0.05) continue;
    const double angle = std::atan2(dy, dx);
    auto& ray = virtual_scan_[binFor(angle)];
    if (range < ray.range) {
      ray = {range, angle, true};
    }
  }
  for (const auto& clear : clearing_rays) {
    if (!std::isfinite(clear.angle) || !std::isfinite(clear.range) ||
        clear.range <= 0) {
      continue;
    }
    const double angle =
        std::atan2(std::sin(clear.angle), std::cos(clear.angle));
    auto& ray = virtual_scan_[binFor(angle)];
    // A real return in a bin bounds any free-space-only observation.
    if (std::isinf(ray.range)) ray = {clear.range, angle, false};
  }
}

void LiteCostmap2D::raytraceAndMarkObstacles(const Pose2D& pose,
                                             double sensor_x, double sensor_y) {
  std::fill(observations_.begin(), observations_.end(), 0);
  int x0, y0;
  if (!worldToMap(sensor_x, sensor_y, x0, y0)) {
    throw std::logic_error("sensor origin outside rolling window");
  }
  for (const auto& ray : virtual_scan_) {
    if (!std::isfinite(ray.range)) continue;
    bool observed_endpoint = ray.hit && ray.range <= cfg_.raytrace_max_range;
    const bool mark = observed_endpoint && ray.range <= cfg_.obstacle_max_range;
    const double range = std::min(ray.range, cfg_.raytrace_max_range);
    double wx = sensor_x + range * std::cos(pose.yaw + ray.angle);
    double wy = sensor_y + range * std::sin(pose.yaw + ray.angle);
    clipRayToMapBounds(sensor_x, sensor_y, wx, wy, observed_endpoint);
    int x1, y1;
    if (worldToMap(wx, wy, x1, y1)) {
      const auto endpoint = !observed_endpoint ? Endpoint::kClear
                            : mark             ? Endpoint::kMark
                                               : Endpoint::kExclude;
      bresenhamRaytraceClear(x0, y0, x1, y1, endpoint);
    }
    if (ray.hit && ray.range > cfg_.raytrace_max_range &&
        ray.range <= cfg_.obstacle_max_range) {
      const double hit_x =
          sensor_x + ray.range * std::cos(pose.yaw + ray.angle);
      const double hit_y =
          sensor_y + ray.range * std::sin(pose.yaw + ray.angle);
      if (worldToMap(hit_x, hit_y, x1, y1)) {
        observations_[y1 * cfg_.size_x + x1] |= OBSERVATION_HIT;
      }
    }
  }
  for (size_t i = 0; i < observations_.size(); ++i) {
    const int score = log_odds_grid_[i];
    if (observations_[i] & OBSERVATION_HIT) {
      log_odds_grid_[i] =
          static_cast<uint8_t>(std::min(100, score + cfg_.hit_weight));
    } else if (observations_[i] & OBSERVATION_CLEAR) {
      log_odds_grid_[i] =
          static_cast<uint8_t>(std::max(0, score - cfg_.miss_weight));
    }
  }
}

void LiteCostmap2D::clipRayToMapBounds(double x0, double y0, double& x1,
                                       double& y1, bool& hit) const {
  const double min_x = origin_x_;
  const double min_y = origin_y_;
  const double max_x =
      std::nextafter(origin_x_ + cfg_.size_x * cfg_.resolution, origin_x_);
  const double max_y =
      std::nextafter(origin_y_ + cfg_.size_y * cfg_.resolution, origin_y_);
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  double t = 1.0;
  if (x1 < min_x) t = std::min(t, (min_x - x0) / dx);
  if (x1 > max_x) t = std::min(t, (max_x - x0) / dx);
  if (y1 < min_y) t = std::min(t, (min_y - y0) / dy);
  if (y1 > max_y) t = std::min(t, (max_y - y0) / dy);
  if (t < 1.0) {
    x1 = std::clamp(x0 + t * dx, min_x, max_x);
    y1 = std::clamp(y0 + t * dy, min_y, max_y);
    hit = false;
  }
}

void LiteCostmap2D::bresenhamRaytraceClear(int x0, int y0, int x1, int y1,
                                           Endpoint endpoint) {
  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1;
  const int sy = y0 < y1 ? 1 : -1;
  int64_t err = static_cast<int64_t>(dx) - dy;
  while (true) {
    const bool at_endpoint = x0 == x1 && y0 == y1;
    if (!at_endpoint || endpoint != Endpoint::kExclude) {
      observations_[y0 * cfg_.size_x + x0] |=
          at_endpoint && endpoint == Endpoint::kMark ? OBSERVATION_HIT
                                                     : OBSERVATION_CLEAR;
    }
    if (at_endpoint) break;
    const int64_t e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void LiteCostmap2D::clearRobotFootprint(const Pose2D& pose, bool clear_scores) {
  int rx, ry;
  if (!worldToMap(pose.x, pose.y, rx, ry)) return;
  const int radius =
      static_cast<int>(std::ceil(cfg_.inscribed_radius / cfg_.resolution));
  const double radius_squared = cfg_.inscribed_radius * cfg_.inscribed_radius;
  for (int y = std::max(0, ry - radius - 1);
       y <= std::min(cfg_.size_y - 1, ry + radius + 1); ++y) {
    for (int x = std::max(0, rx - radius - 1);
         x <= std::min(cfg_.size_x - 1, rx + radius + 1); ++x) {
      double wx, wy;
      mapToWorld(x, y, wx, wy);
      const double dx = wx - pose.x;
      const double dy = wy - pose.y;
      if ((x == rx && y == ry) || dx * dx + dy * dy <= radius_squared) {
        const int idx = y * cfg_.size_x + x;
        if (clear_scores) {
          log_odds_grid_[idx] = 0;
        } else {
          master_costmap_[idx] = FREE_SPACE;
        }
      }
    }
  }
}

void LiteCostmap2D::inflateCostmap() {
  std::fill(inflation_costmap_.begin(), inflation_costmap_.end(), FREE_SPACE);
  std::vector<int> lethal_indices;
  for (size_t i = 0; i < log_odds_grid_.size(); ++i) {
    const auto score = log_odds_grid_[i];
    if (score >= cfg_.occupied_threshold) {
      master_costmap_[i] = LETHAL_OBSTACLE;
      lethal_indices.push_back(static_cast<int>(i));
    } else {
      master_costmap_[i] =
          score <= cfg_.free_threshold ? FREE_SPACE : NO_INFORMATION;
    }
  }
  for (int idx : lethal_indices) {
    const int ox = idx % cfg_.size_x;
    const int oy = idx / cfg_.size_x;
    for (const auto& offset : inflation_lut_) {
      const int nx = ox + offset.dx;
      const int ny = oy + offset.dy;
      if (nx < 0 || nx >= cfg_.size_x || ny < 0 || ny >= cfg_.size_y) continue;
      const int index = ny * cfg_.size_x + nx;
      auto& inflation = inflation_costmap_[index];
      inflation = std::max(inflation, offset.cost);
      auto& cost = master_costmap_[index];
      if (cost != NO_INFORMATION && offset.cost > cost) cost = offset.cost;
    }
  }
}

}  // namespace perception
