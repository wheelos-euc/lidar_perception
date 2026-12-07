// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "modules/lidar_fusion/core/terrain/surface.h"
#include "modules/lidar_traversability/core/patchwork_ground_segmenter.h"

namespace apollo {
namespace lidar_traversability {

enum class CurbExtractionMode {
  kCellVerticalFace,
  kRadialStepPolyline,
};

// All thresholds must be supplied by the caller; this is not a safety model.
struct CurbDiagnosticOptions {
  double min_height_m = 0.0;
  double max_height_m = 0.0;
  double min_vertical_span_m = 0.0;
  double max_abs_normal_z = 0.0;
  double max_plane_eigenvalue_ratio = 0.0;
  double line_inlier_distance_m = 0.0;
  double max_line_gap_m = 0.0;
  double min_line_length_m = 0.0;
  std::size_t min_face_points = 0;
  std::size_t min_line_points = 0;
  std::size_t max_candidates = 0;
  std::size_t ransac_iterations = 0;
  CurbExtractionMode mode = CurbExtractionMode::kCellVerticalFace;
  std::size_t radial_sectors = 360;
  double min_range_m = 2.7;
  double max_range_m = 40.0;
  double radial_step_window_m = 0.45;
  double overheight_veto_height_m = 0.45;
};

struct CurbCandidate {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double height_m = 0.0;
  double normal_x = 0.0;
  double normal_y = 0.0;
  double normal_z = 0.0;
  std::size_t cell_id = 0;
  std::size_t point_count = 0;
  std::vector<uint32_t> point_indices;
};

struct CurbLine {
  double x_begin = 0.0;
  double y_begin = 0.0;
  double x_end = 0.0;
  double y_end = 0.0;
  std::vector<std::size_t> candidate_indices;
};

struct CurbPolyline {
  std::vector<std::size_t> candidate_indices;
  std::vector<std::array<double, 2>> vertices_xy;
  double length_m = 0.0;
};

struct CurbDiagnostic {
  std::vector<CurbCandidate> candidates;
  std::vector<CurbPolyline> polylines;
  // Sides are defined by the sign of y in the surface coordinate frame.
  std::optional<CurbLine> positive_y;
  std::optional<CurbLine> negative_y;
};

bool ValidateCurbDiagnosticOptions(const CurbDiagnosticOptions& options,
                                   std::string* error);
bool ExtractCurbDiagnostic(
    const std::vector<PointXYZI>& cloud,
    const std::vector<uint32_t>& nonground_indices,
    const lidar_fusion::terrain::TerrainEstimate& surface,
    const CurbDiagnosticOptions& options, CurbDiagnostic* result,
    std::string* error);

}  // namespace lidar_traversability
}  // namespace apollo
