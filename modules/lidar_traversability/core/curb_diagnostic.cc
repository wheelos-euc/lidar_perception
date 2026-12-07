// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/curb_diagnostic.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/Eigenvalues"

namespace apollo {
namespace lidar_traversability {
namespace {

bool Fail(const std::string& message, std::string* error) {
  if (error != nullptr) {
    *error = message;
  }
  return false;
}

bool Positive(double value) { return std::isfinite(value) && value > 0.0; }

struct Face {
  std::size_t count = 0;
  bool overheight = false;
  double min_z = std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d products = Eigen::Matrix3d::Zero();
  std::vector<uint32_t> point_indices;
};

std::optional<CurbLine> FitLine(const std::vector<CurbCandidate>& candidates,
                                bool positive,
                                const CurbDiagnosticOptions& options) {
  std::vector<std::size_t> ids;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if ((positive && candidates[i].y > 0.0) ||
        (!positive && candidates[i].y < 0.0)) {
      ids.push_back(i);
    }
  }
  if (ids.size() < options.min_line_points) {
    return std::nullopt;
  }
  std::mt19937 generator(positive ? 1 : 2);
  std::uniform_int_distribution<std::size_t> sample(0, ids.size() - 1);
  std::vector<std::size_t> best;
  for (std::size_t iteration = 0; iteration < options.ransac_iterations;
       ++iteration) {
    const auto& a = candidates[ids[sample(generator)]];
    const auto& b = candidates[ids[sample(generator)]];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < options.min_line_length_m) {
      continue;
    }
    std::vector<std::size_t> inliers;
    for (std::size_t id : ids) {
      const auto& point = candidates[id];
      if (std::abs(dx * (point.y - a.y) - dy * (point.x - a.x)) <=
          options.line_inlier_distance_m * length) {
        inliers.push_back(id);
      }
    }
    if (inliers.size() > best.size()) {
      best = std::move(inliers);
    }
  }
  if (best.size() < options.min_line_points) {
    return std::nullopt;
  }

  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  for (std::size_t id : best) {
    center += Eigen::Vector2d(candidates[id].x, candidates[id].y);
  }
  center /= static_cast<double>(best.size());
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (std::size_t id : best) {
    const Eigen::Vector2d offset =
        Eigen::Vector2d(candidates[id].x, candidates[id].y) - center;
    covariance += offset * offset.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
  if (solver.info() != Eigen::Success || solver.eigenvalues()[1] <= 1e-12) {
    return std::nullopt;
  }
  Eigen::Vector2d direction = solver.eigenvectors().col(1);
  if (direction.x() < 0.0) {
    direction = -direction;
  }
  std::vector<std::pair<double, std::size_t>> ordered;
  for (std::size_t id : best) {
    const Eigen::Vector2d offset =
        Eigen::Vector2d(candidates[id].x, candidates[id].y) - center;
    if (std::abs(direction.x() * offset.y() - direction.y() * offset.x()) <=
        options.line_inlier_distance_m) {
      ordered.emplace_back(direction.dot(offset), id);
    }
  }
  std::sort(ordered.begin(), ordered.end());
  std::size_t best_begin = 0;
  std::size_t best_end = 0;
  std::size_t begin = 0;
  for (std::size_t end = 0; end < ordered.size(); ++end) {
    if (end > 0 &&
        ordered[end].first - ordered[end - 1].first > options.max_line_gap_m) {
      begin = end;
    }
    if (end + 1 - begin > best_end - best_begin) {
      best_begin = begin;
      best_end = end + 1;
    }
  }
  if (best_end - best_begin < options.min_line_points ||
      ordered[best_end - 1].first - ordered[best_begin].first <
          options.min_line_length_m) {
    return std::nullopt;
  }
  const Eigen::Vector2d start = center + direction * ordered[best_begin].first;
  const Eigen::Vector2d end = center + direction * ordered[best_end - 1].first;
  CurbLine line;
  line.x_begin = start.x();
  line.y_begin = start.y();
  line.x_end = end.x();
  line.y_end = end.y();
  for (std::size_t i = best_begin; i < best_end; ++i) {
    line.candidate_indices.push_back(ordered[i].second);
  }
  return line;
}

std::vector<CurbPolyline> BuildPolylines(
    const std::vector<CurbCandidate>& candidates,
    const CurbDiagnosticOptions& options) {
  std::vector<CurbPolyline> polylines;
  const std::size_t count = candidates.size();
  if (count < options.min_line_points) {
    return polylines;
  }
  std::vector<std::vector<std::size_t>> adjacency(count);
  for (std::size_t i = 0; i < count; ++i) {
    for (std::size_t j = i + 1; j < count; ++j) {
      if (std::hypot(candidates[i].x - candidates[j].x,
                     candidates[i].y - candidates[j].y) <=
          options.max_line_gap_m) {
        adjacency[i].push_back(j);
        adjacency[j].push_back(i);
      }
    }
  }
  std::vector<uint8_t> visited(count, 0);
  for (std::size_t seed = 0; seed < count; ++seed) {
    if (visited[seed] != 0) {
      continue;
    }
    std::vector<std::size_t> component;
    std::vector<std::size_t> stack{seed};
    visited[seed] = 1;
    while (!stack.empty()) {
      const std::size_t current = stack.back();
      stack.pop_back();
      component.push_back(current);
      for (std::size_t neighbor : adjacency[current]) {
        if (visited[neighbor] == 0) {
          visited[neighbor] = 1;
          stack.push_back(neighbor);
        }
      }
    }
    if (component.size() < options.min_line_points) {
      continue;
    }
    std::size_t start = *std::min_element(
        component.begin(), component.end(), [&](std::size_t a, std::size_t b) {
          if (adjacency[a].size() != adjacency[b].size()) {
            return adjacency[a].size() < adjacency[b].size();
          }
          return candidates[a].x < candidates[b].x;
        });
    std::vector<uint8_t> used(count, 0);
    std::vector<std::size_t> chain{start};
    used[start] = 1;
    double length_m = 0.0;
    while (true) {
      const std::size_t last = chain.back();
      std::size_t best_next = count;
      double best_dist = options.max_line_gap_m;
      for (std::size_t candidate : component) {
        if (used[candidate] != 0) {
          continue;
        }
        const double dist =
            std::hypot(candidates[candidate].x - candidates[last].x,
                       candidates[candidate].y - candidates[last].y);
        if (dist <= best_dist) {
          best_dist = dist;
          best_next = candidate;
        }
      }
      if (best_next == count) {
        break;
      }
      used[best_next] = 1;
      chain.push_back(best_next);
      length_m += best_dist;
    }
    if (chain.size() >= options.min_line_points &&
        length_m >= options.min_line_length_m) {
      CurbPolyline polyline;
      polyline.length_m = length_m;
      polyline.candidate_indices = std::move(chain);
      polyline.vertices_xy.reserve(polyline.candidate_indices.size());
      for (std::size_t id : polyline.candidate_indices) {
        polyline.vertices_xy.push_back({candidates[id].x, candidates[id].y});
      }
      polylines.push_back(std::move(polyline));
    }
  }
  return polylines;
}

bool ExtractRadialCurb(const std::vector<PointXYZI>& cloud,
                       const lidar_fusion::terrain::TerrainEstimate& surface,
                       const CurbDiagnosticOptions& options,
                       CurbDiagnostic* output, std::string* error) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kGroundLookbackM = 1.2;
  constexpr double kPreStepMarginM = 0.15;
  constexpr double kPostStepMarginM = 0.30;
  struct RayPoint {
    double radius;
    uint32_t index;
    std::size_t cell_id;
    bool supported;
    double cell_z;
  };
  std::vector<std::vector<RayPoint>> sectors(options.radial_sectors);
  const auto& config = surface.config;
  for (std::size_t idx = 0; idx < cloud.size(); ++idx) {
    const auto& point = cloud[idx];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      return Fail("cloud point is non-finite", error);
    }
    if (point.x < config.x_min || point.x >= config.x_max ||
        point.y < config.y_min || point.y >= config.y_max) {
      continue;
    }
    const double radius =
        std::hypot(static_cast<double>(point.x), static_cast<double>(point.y));
    if (radius < options.min_range_m || radius >= options.max_range_m ||
        radius == 0.0) {
      continue;
    }
    const auto ix =
        static_cast<std::size_t>((point.x - config.x_min) / config.cell_size);
    const auto iy =
        static_cast<std::size_t>((point.y - config.y_min) / config.cell_size);
    if (ix >= surface.nx || iy >= surface.ny) {
      continue;
    }
    const std::size_t cell_id = surface.CellId(ix, iy);
    const auto& cell = surface.cells[cell_id];
    const bool supported =
        cell.status == lidar_fusion::terrain::CellStatus::kSupported &&
        cell.has_elevation && std::isfinite(cell.elevation_z);
    const double angle =
        std::atan2(static_cast<double>(point.y), static_cast<double>(point.x));
    const auto sector =
        static_cast<std::size_t>((angle + kPi) * options.radial_sectors /
                                 (2.0 * kPi)) %
        options.radial_sectors;
    sectors[sector].push_back({radius, static_cast<uint32_t>(idx), cell_id,
                               supported, supported ? cell.elevation_z : 0.0});
  }

  for (auto& ray : sectors) {
    if (ray.size() < options.min_face_points) {
      continue;
    }
    std::sort(ray.begin(), ray.end(),
              [](const RayPoint& lhs, const RayPoint& rhs) {
                return lhs.radius < rhs.radius;
              });
    bool has_inner_ground = false;
    double inner_ground_z = 0.0;
    double inner_ground_r = 0.0;
    std::size_t inner_ground_count = 0;

    auto lookup_inner_ground = [&](double x, double y, double radius,
                                   double* ground_z) {
      if (radius <= config.cell_size) {
        return false;
      }
      const double ux = x / radius;
      const double uy = y / radius;
      for (double d = config.cell_size; d <= kGroundLookbackM;
           d += config.cell_size) {
        const double gx = x - ux * d;
        const double gy = y - uy * d;
        if (gx < config.x_min || gx >= config.x_max || gy < config.y_min ||
            gy >= config.y_max) {
          continue;
        }
        const auto gix =
            static_cast<std::size_t>((gx - config.x_min) / config.cell_size);
        const auto giy =
            static_cast<std::size_t>((gy - config.y_min) / config.cell_size);
        if (gix >= surface.nx || giy >= surface.ny) {
          continue;
        }
        const auto& gcell = surface.cells[surface.CellId(gix, giy)];
        if (gcell.status == lidar_fusion::terrain::CellStatus::kSupported &&
            gcell.has_elevation && std::isfinite(gcell.elevation_z)) {
          *ground_z = gcell.elevation_z;
          return true;
        }
      }
      return false;
    };

    for (std::size_t i = 0; i < ray.size(); ++i) {
      const auto& rp = ray[i];
      const auto& pt = cloud[rp.index];
      double ref_ground_z = inner_ground_z;
      bool valid_ref = has_inner_ground && inner_ground_count >= 1 &&
                       (rp.radius - inner_ground_r <= kGroundLookbackM);
      if (!valid_ref) {
        valid_ref = lookup_inner_ground(pt.x, pt.y, rp.radius, &ref_ground_z);
      }
      if (rp.supported && std::abs(pt.z - rp.cell_z) < options.min_height_m) {
        if (!valid_ref ||
            (static_cast<double>(pt.z) - ref_ground_z < options.min_height_m &&
             rp.cell_z - ref_ground_z < options.min_height_m)) {
          inner_ground_z = rp.cell_z;
          inner_ground_r = rp.radius;
          ++inner_ground_count;
          has_inner_ground = true;
          continue;
        }
      }
      if (!valid_ref) {
        continue;
      }
      const double rel_z = static_cast<double>(pt.z) - ref_ground_z;
      if (rel_z < options.min_height_m || rel_z > options.max_height_m) {
        continue;
      }
      const double r_start = rp.radius;
      bool co_located_wall = false;
      for (std::size_t k = 0; k < ray.size(); ++k) {
        if (ray[k].radius < r_start - kPreStepMarginM) {
          continue;
        }
        if (ray[k].radius > r_start + kPostStepMarginM) {
          break;
        }
        if (static_cast<double>(cloud[ray[k].index].z) - ref_ground_z >
            options.overheight_veto_height_m) {
          co_located_wall = true;
          break;
        }
      }
      if (co_located_wall) {
        break;
      }
      std::vector<uint32_t> step_indices;
      double sum_x = 0.0;
      double sum_y = 0.0;
      double sum_z = 0.0;
      double min_z = std::numeric_limits<double>::infinity();
      double max_z = -std::numeric_limits<double>::infinity();
      std::size_t j = i;
      for (; j < ray.size() &&
             ray[j].radius <= r_start + options.radial_step_window_m;
           ++j) {
        const auto& cand = cloud[ray[j].index];
        const double dz = static_cast<double>(cand.z) - ref_ground_z;
        if (dz >= options.min_height_m && dz <= options.max_height_m) {
          step_indices.push_back(ray[j].index);
          sum_x += cand.x;
          sum_y += cand.y;
          sum_z += cand.z;
          min_z = std::min(min_z, static_cast<double>(cand.z));
          max_z = std::max(max_z, static_cast<double>(cand.z));
        }
      }
      if (step_indices.size() >= options.min_face_points &&
          max_z - min_z >= options.min_vertical_span_m) {
        if (output->candidates.size() == options.max_candidates) {
          return Fail("curb diagnostic exceeds the candidate limit", error);
        }
        const double inv = 1.0 / static_cast<double>(step_indices.size());
        const double cx = sum_x * inv;
        const double cy = sum_y * inv;
        const double cz = sum_z * inv;
        const double c_norm = std::hypot(cx, cy);
        const double nx = c_norm > 1e-6 ? -cx / c_norm : 0.0;
        const double ny = c_norm > 1e-6 ? -cy / c_norm : 0.0;
        output->candidates.push_back({cx, cy, cz, cz - ref_ground_z, nx, ny,
                                      0.0, rp.cell_id, step_indices.size(),
                                      std::move(step_indices)});
        break;
      }
    }
  }
  output->polylines = BuildPolylines(output->candidates, options);
  output->positive_y = FitLine(output->candidates, true, options);
  output->negative_y = FitLine(output->candidates, false, options);
  return true;
}

}  // namespace

bool ValidateCurbDiagnosticOptions(const CurbDiagnosticOptions& options,
                                   std::string* error) {
  const std::size_t min_face =
      options.mode == CurbExtractionMode::kCellVerticalFace ? 3 : 2;
  if (!Positive(options.min_height_m) || !Positive(options.max_height_m) ||
      options.max_height_m <= options.min_height_m ||
      !Positive(options.min_vertical_span_m) ||
      options.min_vertical_span_m >
          options.max_height_m - options.min_height_m ||
      !std::isfinite(options.max_abs_normal_z) ||
      options.max_abs_normal_z < 0.0 || options.max_abs_normal_z >= 1.0 ||
      !Positive(options.max_plane_eigenvalue_ratio) ||
      options.max_plane_eigenvalue_ratio >= 1.0 ||
      !Positive(options.line_inlier_distance_m) ||
      !Positive(options.max_line_gap_m) ||
      !Positive(options.min_line_length_m) ||
      options.min_face_points < min_face || options.min_line_points < 2 ||
      options.max_candidates < 2 ||
      options.max_candidates > lidar_fusion::terrain::kMaxGridCells ||
      options.ransac_iterations == 0 || options.ransac_iterations > 1024) {
    return Fail("invalid curb diagnostic options", error);
  }
  if (options.mode == CurbExtractionMode::kRadialStepPolyline &&
      (options.radial_sectors < 36 || options.radial_sectors > 1440 ||
       !std::isfinite(options.min_range_m) || options.min_range_m < 0.0 ||
       !std::isfinite(options.max_range_m) ||
       options.max_range_m <= options.min_range_m ||
       !Positive(options.radial_step_window_m) ||
       !Positive(options.overheight_veto_height_m) ||
       options.overheight_veto_height_m <= options.max_height_m)) {
    return Fail("invalid radial curb diagnostic options", error);
  }
  return true;
}

bool ExtractCurbDiagnostic(
    const std::vector<PointXYZI>& cloud,
    const std::vector<uint32_t>& nonground_indices,
    const lidar_fusion::terrain::TerrainEstimate& surface,
    const CurbDiagnosticOptions& options, CurbDiagnostic* result,
    std::string* error) {
  if (result == nullptr) {
    return Fail("curb diagnostic result is null", error);
  }
  if (cloud.size() > lidar_fusion::terrain::kMaxInputPoints) {
    return Fail("curb diagnostic point count exceeds the limit", error);
  }
  if (!ValidateCurbDiagnosticOptions(options, error) ||
      !lidar_fusion::terrain::ValidateSurfaceConfig(surface.config, error)) {
    return false;
  }
  const auto nx = static_cast<std::size_t>(
      std::llround((surface.config.x_max - surface.config.x_min) /
                   surface.config.cell_size));
  const auto ny = static_cast<std::size_t>(
      std::llround((surface.config.y_max - surface.config.y_min) /
                   surface.config.cell_size));
  if (surface.nx != nx || surface.ny != ny || surface.cells.size() != nx * ny) {
    return Fail("curb diagnostic surface dimensions do not match", error);
  }
  std::vector<uint8_t> seen(cloud.size(), 0);
  for (uint32_t index : nonground_indices) {
    if (index >= cloud.size() || seen[index] != 0) {
      return Fail("invalid or duplicate non-ground point index", error);
    }
    seen[index] = 1;
  }
  if (options.mode == CurbExtractionMode::kRadialStepPolyline) {
    CurbDiagnostic output;
    if (!ExtractRadialCurb(cloud, surface, options, &output, error)) {
      return false;
    }
    *result = std::move(output);
    if (error != nullptr) {
      error->clear();
    }
    return true;
  }
  std::vector<Face> faces(surface.cells.size());
  for (uint32_t index : nonground_indices) {
    const auto& point = cloud[index];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      return Fail("non-ground point is non-finite", error);
    }
    const auto& config = surface.config;
    if (point.x < config.x_min || point.x >= config.x_max ||
        point.y < config.y_min || point.y >= config.y_max) {
      continue;
    }
    const auto x =
        static_cast<std::size_t>((point.x - config.x_min) / config.cell_size);
    const auto y =
        static_cast<std::size_t>((point.y - config.y_min) / config.cell_size);
    if (x >= nx || y >= ny) {
      return Fail("point lies outside the curb diagnostic grid", error);
    }
    const auto id = surface.CellId(x, y);
    const auto& cell = surface.cells[id];
    if (!cell.has_elevation ||
        cell.status != lidar_fusion::terrain::CellStatus::kSupported) {
      continue;
    }
    if (!std::isfinite(cell.elevation_z)) {
      return Fail("supported curb diagnostic surface elevation is non-finite",
                  error);
    }
    const double height = point.z - cell.elevation_z;
    auto& face = faces[id];
    if (height > options.max_height_m) {
      face.overheight = true;
      continue;
    }
    if (height < options.min_height_m) {
      continue;
    }
    const Eigen::Vector3d p(point.x, point.y, point.z);
    ++face.count;
    face.min_z = std::min(face.min_z, static_cast<double>(point.z));
    face.max_z = std::max(face.max_z, static_cast<double>(point.z));
    face.sum += p;
    face.products += p * p.transpose();
    face.point_indices.push_back(index);
  }
  CurbDiagnostic output;
  for (std::size_t id = 0; id < faces.size(); ++id) {
    const auto& face = faces[id];
    if (face.overheight || face.count < options.min_face_points ||
        face.max_z - face.min_z < options.min_vertical_span_m) {
      continue;
    }
    const Eigen::Vector3d center = face.sum / static_cast<double>(face.count);
    const Eigen::Matrix3d covariance =
        face.products / static_cast<double>(face.count) -
        center * center.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success || solver.eigenvalues()[1] <= 1e-12 ||
        std::max(0.0, solver.eigenvalues()[0]) >
            options.max_plane_eigenvalue_ratio * solver.eigenvalues()[1]) {
      continue;
    }
    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (std::abs(normal.z()) > options.max_abs_normal_z) {
      continue;
    }
    if (output.candidates.size() == options.max_candidates) {
      return Fail("curb diagnostic exceeds the candidate limit", error);
    }
    output.candidates.push_back({center.x(), center.y(), center.z(),
                                 center.z() - surface.cells[id].elevation_z,
                                 normal.x(), normal.y(), normal.z(), id,
                                 face.count, face.point_indices});
  }
  output.positive_y = FitLine(output.candidates, true, options);
  output.negative_y = FitLine(output.candidates, false, options);
  *result = std::move(output);
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
