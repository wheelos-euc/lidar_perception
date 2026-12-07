// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/geometry_traversability.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/Geometry"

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

bool GeometryTraversabilityPipeline::Init(
    const GeometryPipelineOptions& options, std::string* error) {
  initialized_ = false;
  if (options.surface.coordinate_frame.empty() ||
      !std::isfinite(options.surface.x_min) ||
      !std::isfinite(options.surface.x_max) ||
      !std::isfinite(options.surface.y_min) ||
      !std::isfinite(options.surface.y_max) ||
      options.surface.x_max <= options.surface.x_min ||
      options.surface.y_max <= options.surface.y_min) {
    return Fail("invalid geometry pipeline surface bounds or frame", error);
  }
  if (!lidar_fusion::terrain::ValidateSurfaceConfig(options.surface, error)) {
    return false;
  }
  if (options.curb_diagnostic.has_value() &&
      !ValidateCurbDiagnosticOptions(*options.curb_diagnostic, error)) {
    return false;
  }
  if (!std::isfinite(options.min_obstacle_height_m) ||
      options.min_obstacle_height_m <= 0.0 ||
      !std::isfinite(options.max_obstacle_height_m) ||
      options.max_obstacle_height_m <= options.min_obstacle_height_m) {
    return Fail("invalid geometry pipeline obstacle height bounds", error);
  }
  if (options.visibility_coverage.has_value() &&
      !ValidateVisibilityCoverageOptions(*options.visibility_coverage, error)) {
    return false;
  }
  if (!ground_segmenter_.Init(options.ground, error)) {
    return false;
  }
  options_ = options;
  initialized_ = true;
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

bool GeometryTraversabilityPipeline::Process(
    const std::vector<PointXYZI>& cloud, GeometryPipelineResult* result,
    std::string* error) {
  return ProcessPrepared(cloud, nullptr, result, error);
}

bool GeometryTraversabilityPipeline::ProcessWithEvidence(
    const std::vector<PointXYZI>& cloud, uint64_t timestamp_ns,
    const GravitySample* gravity, const CoverageEvidence* coverage,
    GeometryPipelineResult* result, std::string* error) {
  const auto start = std::chrono::steady_clock::now();
  if (!initialized_) {
    return Fail("geometry traversability pipeline is not initialized", error);
  }
  if (result == nullptr) {
    return Fail("geometry pipeline result is null", error);
  }
  if (cloud.size() > options_.ground.max_points) {
    return Fail("point cloud exceeds the configured point limit", error);
  }
  if (coverage != nullptr && options_.visibility_coverage.has_value()) {
    return Fail("external coverage conflicts with visibility coverage option",
                error);
  }
  if (coverage != nullptr) {
    const auto& config = options_.surface;
    const auto nx = static_cast<std::size_t>(
        std::llround((config.x_max - config.x_min) / config.cell_size));
    const auto ny = static_cast<std::size_t>(
        std::llround((config.y_max - config.y_min) / config.cell_size));
    if (coverage->timestamp_ns != timestamp_ns ||
        coverage->coordinate_frame != config.coordinate_frame ||
        coverage->x_min != config.x_min || coverage->y_min != config.y_min ||
        coverage->cell_size != config.cell_size || coverage->nx != nx ||
        coverage->ny != ny || coverage->observed.size() != nx * ny ||
        std::any_of(coverage->observed.begin(), coverage->observed.end(),
                    [](uint8_t observed) { return observed > 1; })) {
      return Fail("coverage evidence does not match the scan and terrain grid",
                  error);
    }
  }

  std::vector<PointXYZI> aligned;
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  if (gravity != nullptr) {
    const uint64_t skew = timestamp_ns >= gravity->timestamp_ns
                              ? timestamp_ns - gravity->timestamp_ns
                              : gravity->timestamp_ns - timestamp_ns;
    const Eigen::Vector3d up(gravity->up[0], gravity->up[1], gravity->up[2]);
    const double up_norm = up.stableNorm();
    if (skew > gravity->max_skew_ns || !up.allFinite() ||
        !std::isfinite(up_norm) || up_norm < 1e-12) {
      return Fail("invalid or stale gravity sample", error);
    }
    const Eigen::Vector3d normalized_up = up / up_norm;
    if (normalized_up.z() <= -1.0 + 1e-12) {
      return Fail("gravity direction has an ambiguous 180-degree alignment",
                  error);
    }
    rotation = Eigen::Quaterniond::FromTwoVectors(normalized_up,
                                                  Eigen::Vector3d::UnitZ());
    aligned.reserve(cloud.size());
    for (const auto& point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
        return Fail("point cloud contains non-finite values", error);
      }
      const Eigen::Vector3d transformed =
          rotation * Eigen::Vector3d(point.x, point.y, point.z);
      PointXYZI output{static_cast<float>(transformed.x()),
                       static_cast<float>(transformed.y()),
                       static_cast<float>(transformed.z()), point.intensity};
      if (!std::isfinite(output.x) || !std::isfinite(output.y) ||
          !std::isfinite(output.z)) {
        return Fail("gravity-aligned point exceeds float limits", error);
      }
      aligned.push_back(output);
    }
  }

  GeometryPipelineResult output;
  if (!ProcessPrepared(gravity == nullptr ? cloud : aligned, coverage, &output,
                       error)) {
    return false;
  }
  output.gravity_aligned = gravity != nullptr;
  output.rotation_wxyz = {rotation.w(), rotation.x(), rotation.y(),
                          rotation.z()};
  output.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - start)
                          .count();
  *result = std::move(output);
  return true;
}

bool GeometryTraversabilityPipeline::ProcessPrepared(
    const std::vector<PointXYZI>& cloud, const CoverageEvidence* coverage,
    GeometryPipelineResult* result, std::string* error) {
  if (!initialized_) {
    return Fail("geometry traversability pipeline is not initialized", error);
  }
  if (result == nullptr) {
    return Fail("geometry pipeline result is null", error);
  }
  const auto start = std::chrono::steady_clock::now();
  GeometryPipelineResult output;
  const auto ground_start = std::chrono::steady_clock::now();
  if (!ground_segmenter_.Segment(cloud, &output.ground, error)) {
    return false;
  }
  const auto ground_end = std::chrono::steady_clock::now();
  output.ground_adapter_elapsed_ms =
      std::chrono::duration<double, std::milli>(ground_end - ground_start)
          .count();

  std::vector<lidar_fusion::terrain::Point> ground_points;
  ground_points.reserve(output.ground.ground_indices.size());
  for (uint32_t index : output.ground.ground_indices) {
    const auto& point = cloud[index];
    lidar_fusion::terrain::Point terrain_point;
    terrain_point.id = index;
    terrain_point.x = point.x;
    terrain_point.y = point.y;
    terrain_point.z = point.z;
    ground_points.push_back(terrain_point);
  }
  const auto surface_start = std::chrono::steady_clock::now();
  output.surface_input_elapsed_ms =
      std::chrono::duration<double, std::milli>(surface_start - ground_end)
          .count();
  if (!lidar_fusion::terrain::EstimateSurface(ground_points, options_.surface,
                                              std::nullopt, &output.surface,
                                              error)) {
    return false;
  }

  const auto risk_start = std::chrono::steady_clock::now();
  output.surface_estimation_elapsed_ms =
      std::chrono::duration<double, std::milli>(risk_start - surface_start)
          .count();

  if (options_.gate_ground_with_surface || options_.all_point_obstacle_risk) {
    // Build a reference ground height field seeded at continuous kSupported
    // cells and bridged across sparse LiDAR ring gaps (<= 2.2 m) only when
    // Patchwork ground points satisfy local slope continuity and low vertical
    // spread. terrain_candidate itself still comes strictly from
    // EstimateSurface.
    const std::size_t num_cells = output.surface.cells.size();
    std::vector<uint8_t> ref_valid(num_cells, 0);
    std::vector<double> ref_z(num_cells, 0.0);
    std::vector<std::vector<float>> cell_ground_z(num_cells);
    for (uint32_t index : output.ground.ground_indices) {
      const auto& point = cloud[index];
      if (point.x < options_.surface.x_min ||
          point.x >= options_.surface.x_max ||
          point.y < options_.surface.y_min ||
          point.y >= options_.surface.y_max) {
        continue;
      }
      const std::size_t x = static_cast<std::size_t>(
          (point.x - options_.surface.x_min) / options_.surface.cell_size);
      const std::size_t y = static_cast<std::size_t>(
          (point.y - options_.surface.y_min) / options_.surface.cell_size);
      if (x < output.surface.nx && y < output.surface.ny) {
        cell_ground_z[output.surface.CellId(x, y)].push_back(point.z);
      }
    }
    std::vector<uint8_t> cand_valid(num_cells, 0);
    std::vector<double> cand_z(num_cells, 0.0);
    constexpr double kMaxCandSpreadM = 0.25;
    for (std::size_t id = 0; id < num_cells; ++id) {
      const auto& cell = output.surface.cells[id];
      if (cell.status == lidar_fusion::terrain::CellStatus::kSupported &&
          cell.has_elevation && std::isfinite(cell.elevation_z)) {
        ref_valid[id] = 1;
        ref_z[id] = cell.elevation_z;
        continue;
      }
      auto& zs = cell_ground_z[id];
      if (zs.empty()) {
        continue;
      }
      const auto minmax = std::minmax_element(zs.begin(), zs.end());
      if (static_cast<double>(*minmax.second - *minmax.first) >
          kMaxCandSpreadM) {
        continue;
      }
      const std::size_t mid = zs.size() / 2;
      std::nth_element(zs.begin(), zs.begin() + mid, zs.end());
      cand_valid[id] = 1;
      cand_z[id] = static_cast<double>(zs[mid]);
    }
    if (options_.gate_ground_with_surface) {
      std::deque<std::size_t> queue;
      for (std::size_t id = 0; id < num_cells; ++id) {
        if (ref_valid[id] != 0) {
          queue.push_back(id);
        }
      }
      const int hop_cells = std::max(
          1, static_cast<int>(std::ceil(2.2 / options_.surface.cell_size)));
      constexpr double kMaxBridgeDistM = 2.2;
      const double ground_tol =
          std::max(options_.surface.ground_tolerance, 0.125);
      const int nx_int = static_cast<int>(output.surface.nx);
      const int ny_int = static_cast<int>(output.surface.ny);
      while (!queue.empty()) {
        const std::size_t curr = queue.front();
        queue.pop_front();
        const int ix = static_cast<int>(curr / output.surface.ny);
        const int iy = static_cast<int>(curr % output.surface.ny);
        for (int dx = -hop_cells; dx <= hop_cells; ++dx) {
          const int nx_i = ix + dx;
          if (nx_i < 0 || nx_i >= nx_int) {
            continue;
          }
          for (int dy = -hop_cells; dy <= hop_cells; ++dy) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int ny_i = iy + dy;
            if (ny_i < 0 || ny_i >= ny_int) {
              continue;
            }
            const double dist =
                std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
                options_.surface.cell_size;
            if (dist > kMaxBridgeDistM) {
              continue;
            }
            const std::size_t nid = output.surface.CellId(
                static_cast<std::size_t>(nx_i), static_cast<std::size_t>(ny_i));
            if (ref_valid[nid] != 0 || cand_valid[nid] == 0) {
              continue;
            }
            const double allowed_dz =
                options_.surface.max_slope_gradient * dist + ground_tol;
            if (std::abs(cand_z[nid] - ref_z[curr]) <= allowed_dz) {
              ref_valid[nid] = 1;
              ref_z[nid] = cand_z[nid];
              queue.push_back(nid);
            }
          }
        }
      }

      std::vector<uint8_t> is_ground(cloud.size(), 0);
      for (uint32_t index : output.ground.ground_indices) {
        is_ground[index] = 1;
      }
      for (std::size_t row = 0; row < ground_points.size(); ++row) {
        const uint32_t orig_index = ground_points[row].id;
        const auto& point_result = output.surface.points[row];
        if (point_result.cell_id < 0) {
          continue;
        }
        const std::size_t cid = static_cast<std::size_t>(point_result.cell_id);
        bool keep = ref_valid[cid] != 0;
        if (keep && !point_result.ground) {
          const auto& cell = output.surface.cells[cid];
          if (cell.status != lidar_fusion::terrain::CellStatus::kSupported) {
            keep = std::abs(static_cast<double>(cloud[orig_index].z) -
                            ref_z[cid]) <= ground_tol;
          } else {
            const auto selected_it = std::find_if(
                cell.observed_layers.begin(), cell.observed_layers.end(),
                [](const auto& layer) { return layer.selected; });
            keep = selected_it != cell.observed_layers.end() &&
                   point_result.layer_id == selected_it->layer_id &&
                   std::abs(static_cast<double>(cloud[orig_index].z) -
                            ref_z[cid]) <= ground_tol;
          }
        }
        if (!keep) {
          is_ground[orig_index] = 0;
          ++output.demoted_ground_points;
        }
      }
      output.ground.ground_indices.clear();
      output.ground.nonground_indices.clear();
      for (uint32_t i = 0; i < static_cast<uint32_t>(cloud.size()); ++i) {
        if (is_ground[i] != 0) {
          output.ground.ground_indices.push_back(i);
        } else {
          output.ground.nonground_indices.push_back(i);
        }
      }
    }

    lidar_fusion::terrain::RiskGrid risk;
    risk.nx = output.surface.nx;
    risk.ny = output.surface.ny;
    risk.layers.assign(num_cells, 0);
    std::vector<uint8_t> blocked_mask(num_cells, 0);
    const double cell_size = options_.surface.cell_size;

    if (options_.all_point_obstacle_risk) {
      std::vector<uint8_t> is_nonground(cloud.size(), 0);
      for (uint32_t index : output.ground.nonground_indices) {
        is_nonground[index] = 1;
      }
      for (std::size_t idx = 0; idx < cloud.size(); ++idx) {
        const auto& point = cloud[idx];
        if (point.x < options_.surface.x_min ||
            point.x >= options_.surface.x_max ||
            point.y < options_.surface.y_min ||
            point.y >= options_.surface.y_max) {
          continue;
        }
        const std::size_t x = static_cast<std::size_t>(
            (point.x - options_.surface.x_min) / cell_size);
        const std::size_t y = static_cast<std::size_t>(
            (point.y - options_.surface.y_min) / cell_size);
        if (x >= risk.nx || y >= risk.ny) {
          return Fail("obstacle point mapped outside the terrain grid", error);
        }
        const std::size_t cell_id = output.surface.CellId(x, y);
        bool is_obstacle = false;
        if (ref_valid[cell_id] != 0) {
          const double rel_z = static_cast<double>(point.z) - ref_z[cell_id];
          is_obstacle = rel_z >= options_.min_obstacle_height_m &&
                        rel_z <= options_.max_obstacle_height_m;
        } else if (is_nonground[idx] != 0) {
          is_obstacle = true;
        }
        if (is_obstacle && (risk.layers[cell_id] &
                            lidar_fusion::terrain::kMeasuredRisk) == 0) {
          risk.layers[cell_id] |= lidar_fusion::terrain::kMeasuredRisk;
          blocked_mask[cell_id] = 1;
          ++output.measured_obstacle_cells;
        }
      }
    } else {
      for (uint32_t index : output.ground.nonground_indices) {
        const auto& point = cloud[index];
        if (point.x < options_.surface.x_min ||
            point.x >= options_.surface.x_max ||
            point.y < options_.surface.y_min ||
            point.y >= options_.surface.y_max) {
          continue;
        }
        const std::size_t x = static_cast<std::size_t>(
            (point.x - options_.surface.x_min) / cell_size);
        const std::size_t y = static_cast<std::size_t>(
            (point.y - options_.surface.y_min) / cell_size);
        if (x >= risk.nx || y >= risk.ny) {
          return Fail("obstacle point mapped outside the terrain grid", error);
        }
        const std::size_t cell_id = output.surface.CellId(x, y);
        if ((risk.layers[cell_id] & lidar_fusion::terrain::kMeasuredRisk) ==
            0) {
          risk.layers[cell_id] |= lidar_fusion::terrain::kMeasuredRisk;
          blocked_mask[cell_id] = 1;
          ++output.measured_obstacle_cells;
        }
      }
    }
    const auto risk_end = std::chrono::steady_clock::now();
    output.risk_grid_elapsed_ms =
        std::chrono::duration<double, std::milli>(risk_end - risk_start)
            .count();

    if (coverage != nullptr) {
      risk.observed = coverage->observed;
    } else if (options_.visibility_coverage.has_value()) {
      const auto vis_start = std::chrono::steady_clock::now();
      if (!BuildSingleOriginVisibilityCoverage(
              cloud, output.surface, blocked_mask,
              *options_.visibility_coverage, &output.ray_band_proxy, error)) {
        return false;
      }
      risk.observed.assign(num_cells, 0);
      output.ray_band_proxy_applied = true;
      output.ray_band_proxy_elapsed_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - vis_start)
              .count();
    } else {
      risk.observed.assign(num_cells, 0);
    }
    const auto classification_start = std::chrono::steady_clock::now();
    if (!lidar_fusion::terrain::ClassifyTraversability(
            output.surface, options_.limits, risk, &output.traversability,
            error)) {
      return false;
    }
    const auto classification_end = std::chrono::steady_clock::now();
    output.classification_elapsed_ms =
        std::chrono::duration<double, std::milli>(classification_end -
                                                  classification_start)
            .count();
  } else {
    lidar_fusion::terrain::RiskGrid risk;
    risk.nx = output.surface.nx;
    risk.ny = output.surface.ny;
    risk.layers.assign(output.surface.cells.size(), 0);
    std::vector<uint8_t> blocked_mask(output.surface.cells.size(), 0);
    const double cell_size = options_.surface.cell_size;
    for (uint32_t index : output.ground.nonground_indices) {
      const auto& point = cloud[index];
      if (point.x < options_.surface.x_min ||
          point.x >= options_.surface.x_max ||
          point.y < options_.surface.y_min ||
          point.y >= options_.surface.y_max) {
        continue;
      }
      const std::size_t x = static_cast<std::size_t>(
          (point.x - options_.surface.x_min) / cell_size);
      const std::size_t y = static_cast<std::size_t>(
          (point.y - options_.surface.y_min) / cell_size);
      if (x >= risk.nx || y >= risk.ny) {
        return Fail("obstacle point mapped outside the terrain grid", error);
      }
      const std::size_t cell_id = output.surface.CellId(x, y);
      if ((risk.layers[cell_id] & lidar_fusion::terrain::kMeasuredRisk) == 0) {
        risk.layers[cell_id] |= lidar_fusion::terrain::kMeasuredRisk;
        blocked_mask[cell_id] = 1;
        ++output.measured_obstacle_cells;
      }
    }
    const auto risk_end = std::chrono::steady_clock::now();
    output.risk_grid_elapsed_ms =
        std::chrono::duration<double, std::milli>(risk_end - risk_start)
            .count();

    if (coverage != nullptr) {
      risk.observed = coverage->observed;
    } else if (options_.visibility_coverage.has_value()) {
      const auto vis_start = std::chrono::steady_clock::now();
      if (!BuildSingleOriginVisibilityCoverage(
              cloud, output.surface, blocked_mask,
              *options_.visibility_coverage, &output.ray_band_proxy, error)) {
        return false;
      }
      risk.observed.assign(output.surface.cells.size(), 0);
      output.ray_band_proxy_applied = true;
      output.ray_band_proxy_elapsed_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - vis_start)
              .count();
    } else {
      risk.observed.assign(output.surface.cells.size(), 0);
    }
    const auto classification_start = std::chrono::steady_clock::now();
    if (!lidar_fusion::terrain::ClassifyTraversability(
            output.surface, options_.limits, risk, &output.traversability,
            error)) {
      return false;
    }
    const auto classification_end = std::chrono::steady_clock::now();
    output.classification_elapsed_ms =
        std::chrono::duration<double, std::milli>(classification_end -
                                                  classification_start)
            .count();
  }
  if (options_.curb_diagnostic.has_value()) {
    const auto curb_start = std::chrono::steady_clock::now();
    CurbDiagnostic diagnostic;
    if (!ExtractCurbDiagnostic(cloud, output.ground.nonground_indices,
                               output.surface, *options_.curb_diagnostic,
                               &diagnostic, error)) {
      return false;
    }
    output.curb_diagnostic = std::move(diagnostic);
    output.curb_diagnostic_elapsed_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - curb_start)
            .count();
  }

  const auto end = std::chrono::steady_clock::now();
  output.elapsed_ms =
      std::chrono::duration<double, std::milli>(end - start).count();
  *result = std::move(output);
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
