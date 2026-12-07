// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "modules/lidar_fusion/core/terrain/surface.h"
#include "modules/lidar_traversability/core/patchwork_ground_segmenter.h"

namespace apollo {
namespace lidar_traversability {

struct CoverageEvidence {
  uint64_t timestamp_ns = 0;
  std::string coordinate_frame;
  double x_min = 0.0;
  double y_min = 0.0;
  double cell_size = 0.0;
  std::size_t nx = 0;
  std::size_t ny = 0;
  // x-major, as in TerrainEstimate::CellId. A 1 asserts validated coverage of
  // the complete collision-relevant height column, not just a single ray.
  std::vector<uint8_t> observed;
};

struct VisibilityCoverageOptions {
  double band_min_z = 0.15;
  double band_max_z = 2.2;
  std::size_t height_bands = 4;
  double max_range_m = 50.0;
  double sensor_origin_x = 0.0;
  double sensor_origin_y = 0.0;
  double sensor_origin_z = 0.0;
};

bool ValidateVisibilityCoverageOptions(const VisibilityCoverageOptions& options,
                                       std::string* error);

// Experimental ray-band intersections, not validated column coverage.
// A set bit does not prove that the cell or its height column was observed.
bool BuildSingleOriginVisibilityCoverage(
    const std::vector<PointXYZI>& cloud,
    const lidar_fusion::terrain::TerrainEstimate& surface,
    const std::vector<uint8_t>& blocked_cells,
    const VisibilityCoverageOptions& options,
    std::vector<uint8_t>* ray_band_proxy, std::string* error);

}  // namespace lidar_traversability
}  // namespace apollo
