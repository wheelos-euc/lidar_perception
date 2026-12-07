// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/visibility_coverage.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace apollo {
namespace lidar_traversability {
namespace {

bool Fail(const std::string& message, std::string* error) {
  if (error != nullptr) {
    *error = message;
  }
  return false;
}

}  // namespace

bool ValidateVisibilityCoverageOptions(const VisibilityCoverageOptions& options,
                                       std::string* error) {
  if (!std::isfinite(options.band_min_z) ||
      !std::isfinite(options.band_max_z) ||
      options.band_max_z <= options.band_min_z || options.height_bands == 0 ||
      options.height_bands > 32 || !std::isfinite(options.max_range_m) ||
      options.max_range_m <= 0.0 || !std::isfinite(options.sensor_origin_x) ||
      !std::isfinite(options.sensor_origin_y) ||
      !std::isfinite(options.sensor_origin_z)) {
    return Fail("invalid visibility coverage options", error);
  }
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

bool BuildSingleOriginVisibilityCoverage(
    const std::vector<PointXYZI>& cloud,
    const lidar_fusion::terrain::TerrainEstimate& surface,
    const std::vector<uint8_t>& blocked_cells,
    const VisibilityCoverageOptions& options,
    std::vector<uint8_t>* ray_band_proxy, std::string* error) {
  if (ray_band_proxy == nullptr) {
    return Fail("visibility coverage output is null", error);
  }
  if (!ValidateVisibilityCoverageOptions(options, error) ||
      !lidar_fusion::terrain::ValidateSurfaceConfig(surface.config, error)) {
    return false;
  }
  const auto& config = surface.config;
  const auto nx = static_cast<std::size_t>(
      std::llround((config.x_max - config.x_min) / config.cell_size));
  const auto ny = static_cast<std::size_t>(
      std::llround((config.y_max - config.y_min) / config.cell_size));
  if (surface.nx != nx || surface.ny != ny || surface.cells.size() != nx * ny ||
      blocked_cells.size() != nx * ny) {
    return Fail("visibility coverage surface or blocked mask size mismatch",
                error);
  }
  if (nx > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
      ny > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return Fail("visibility coverage grid dimensions exceed index bounds",
                error);
  }
  const double ox = options.sensor_origin_x;
  const double oy = options.sensor_origin_y;
  const double oz = options.sensor_origin_z;
  const int nx_int = static_cast<int>(nx);
  const int ny_int = static_cast<int>(ny);
  const int origin_ix =
      static_cast<int>(std::floor((ox - config.x_min) / config.cell_size));
  const int origin_iy =
      static_cast<int>(std::floor((oy - config.y_min) / config.cell_size));
  if (origin_ix < 0 || origin_iy < 0 || origin_ix >= nx_int ||
      origin_iy >= ny_int) {
    return Fail("visibility sensor origin lies outside the terrain grid",
                error);
  }

  std::vector<uint32_t> masks(surface.cells.size(), 0U);
  const double band_width = (options.band_max_z - options.band_min_z) /
                            static_cast<double>(options.height_bands);
  const double infinity = std::numeric_limits<double>::infinity();
  const std::size_t max_steps = nx + ny + 4;

  for (const auto& point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      return Fail("visibility coverage point cloud contains non-finite values",
                  error);
    }
    const double dx = static_cast<double>(point.x) - ox;
    const double dy = static_cast<double>(point.y) - oy;
    const double dz = static_cast<double>(point.z) - oz;
    const double range = std::hypot(dx, dy);
    if (range <= 1e-6) {
      continue;
    }
    const double t_end =
        range > options.max_range_m ? options.max_range_m / range : 1.0;

    int ix = origin_ix;
    int iy = origin_iy;
    const int sx = dx > 0.0 ? 1 : (dx < 0.0 ? -1 : 0);
    const int sy = dy > 0.0 ? 1 : (dy < 0.0 ? -1 : 0);
    const double tx = sx != 0 ? config.cell_size / std::abs(dx) : infinity;
    const double ty = sy != 0 ? config.cell_size / std::abs(dy) : infinity;
    double next_x =
        sx != 0
            ? (config.x_min + (ix + (sx > 0 ? 1 : 0)) * config.cell_size - ox) /
                  dx
            : infinity;
    double next_y =
        sy != 0
            ? (config.y_min + (iy + (sy > 0 ? 1 : 0)) * config.cell_size - oy) /
                  dy
            : infinity;

    double t_curr = 0.0;
    for (std::size_t step = 0; step <= max_steps; ++step) {
      if (ix < 0 || iy < 0 || ix >= nx_int || iy >= ny_int) {
        break;
      }
      const std::size_t id = surface.CellId(static_cast<std::size_t>(ix),
                                            static_cast<std::size_t>(iy));
      if (blocked_cells[id] != 0) {
        break;
      }
      const double t_next = std::min({next_x, next_y, t_end});
      const auto& cell = surface.cells[id];
      if (t_next > t_curr &&
          cell.status == lidar_fusion::terrain::CellStatus::kSupported &&
          cell.has_elevation && std::isfinite(cell.elevation_z)) {
        const double za = oz + dz * t_curr - cell.elevation_z;
        const double zb = oz + dz * t_next - cell.elevation_z;
        const double low_z = std::min(za, zb);
        const double high_z = std::max(za, zb);
        if (high_z >= options.band_min_z && low_z < options.band_max_z) {
          const int b_min = std::max(
              0, static_cast<int>(
                     std::floor((low_z - options.band_min_z) / band_width)));
          const int b_max = std::min(
              static_cast<int>(options.height_bands) - 1,
              static_cast<int>(
                  std::floor((high_z - options.band_min_z) / band_width)));
          for (int b = b_min; b <= b_max; ++b) {
            masks[id] |= (1U << static_cast<unsigned>(b));
          }
        }
      }
      if (t_next >= t_end) {
        break;
      }
      t_curr = t_next;
      if (next_x <= next_y) {
        ix += sx;
        next_x += tx;
      } else {
        iy += sy;
        next_y += ty;
      }
    }
  }

  const uint32_t full_mask =
      options.height_bands == 32
          ? 0xFFFFFFFFU
          : ((1U << static_cast<unsigned>(options.height_bands)) - 1U);

  std::vector<uint8_t> output(surface.cells.size(), 0);
  for (std::size_t id = 0; id < surface.cells.size(); ++id) {
    if (blocked_cells[id] == 0 &&
        surface.cells[id].status ==
            lidar_fusion::terrain::CellStatus::kSupported &&
        (masks[id] & full_mask) == full_mask) {
      output[id] = 1;
    }
  }
  *ray_band_proxy = std::move(output);
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
