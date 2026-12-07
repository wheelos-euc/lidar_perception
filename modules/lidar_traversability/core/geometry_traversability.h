// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "modules/lidar_fusion/core/terrain/surface.h"
#include "modules/lidar_fusion/core/terrain/traversability.h"
#include "modules/lidar_traversability/core/curb_diagnostic.h"
#include "modules/lidar_traversability/core/patchwork_ground_segmenter.h"
#include "modules/lidar_traversability/core/visibility_coverage.h"

namespace apollo {
namespace lidar_traversability {

struct GeometryPipelineOptions {
  PatchworkOptions ground;
  lidar_fusion::terrain::SurfaceConfig surface;
  lidar_fusion::terrain::TraversabilityLimits limits;
  std::optional<CurbDiagnosticOptions> curb_diagnostic;
  // When true, points inside the surface ROI that lack continuous ground
  // support are demoted from ground_indices to nonground_indices.
  bool gate_ground_with_surface = false;
  // When true, kMeasuredRisk is evaluated over all finite in-ROI points
  // relative to the supported surface elevation (within the obstacle column)
  // rather than relying only on Patchwork++ nonground_indices.
  bool all_point_obstacle_risk = false;
  double min_obstacle_height_m = 0.15;
  double max_obstacle_height_m = 2.5;
  // Experimental ray-band intersection proxy; never used as coverage.
  std::optional<VisibilityCoverageOptions> visibility_coverage;
};

struct GeometryPipelineResult {
  GroundSegmentationResult ground;
  lidar_fusion::terrain::TerrainEstimate surface;
  lidar_fusion::terrain::TraversabilityEstimate traversability;
  std::optional<CurbDiagnostic> curb_diagnostic;
  std::size_t measured_obstacle_cells = 0;
  std::size_t demoted_ground_points = 0;
  // Empty when disabled; otherwise x-major diagnostic bits, not coverage.
  std::vector<uint8_t> ray_band_proxy;
  bool ray_band_proxy_applied = false;
  bool gravity_aligned = false;
  // Rotation from input sensor coordinates to gravity-aligned coordinates.
  std::array<double, 4> rotation_wxyz = {1.0, 0.0, 0.0, 0.0};
  double ground_adapter_elapsed_ms = 0.0;
  double surface_input_elapsed_ms = 0.0;
  double surface_estimation_elapsed_ms = 0.0;
  double risk_grid_elapsed_ms = 0.0;
  double ray_band_proxy_elapsed_ms = 0.0;
  double classification_elapsed_ms = 0.0;
  double curb_diagnostic_elapsed_ms = 0.0;
  double elapsed_ms = 0.0;
};

struct GravitySample {
  // Gravity-up direction expressed in the LiDAR frame after IMU extrinsics.
  std::array<double, 3> up = {0.0, 0.0, 0.0};
  uint64_t timestamp_ns = 0;
  uint64_t max_skew_ns = 0;
};

class GeometryTraversabilityPipeline {
 public:
  bool Init(const GeometryPipelineOptions& options, std::string* error);
  bool Process(const std::vector<PointXYZI>& cloud,
               GeometryPipelineResult* result, std::string* error);
  bool ProcessWithEvidence(const std::vector<PointXYZI>& cloud,
                           uint64_t timestamp_ns, const GravitySample* gravity,
                           const CoverageEvidence* coverage,
                           GeometryPipelineResult* result, std::string* error);

 private:
  bool ProcessPrepared(const std::vector<PointXYZI>& cloud,
                       const CoverageEvidence* coverage,
                       GeometryPipelineResult* result, std::string* error);
  GeometryPipelineOptions options_;
  PatchworkGroundSegmenter ground_segmenter_;
  bool initialized_ = false;
};

}  // namespace lidar_traversability
}  // namespace apollo
