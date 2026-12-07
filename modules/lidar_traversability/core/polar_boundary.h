// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "modules/lidar_traversability/core/patchwork_ground_segmenter.h"

namespace apollo {
namespace lidar_traversability {

constexpr std::size_t kPolarRays = 360;

struct PolarHit {
  bool observed = false;
  float distance = 0.0F;
  uint32_t point_index = 0;
};

using PolarBoundary = std::array<PolarHit, kPolarRays>;

// A hit is an observed non-ground return, not proof of obstacle or free space.
bool ExtractPolarBoundary(const std::vector<PointXYZI>& cloud,
                          const std::vector<uint32_t>& nonground_indices,
                          float min_range, float max_range,
                          PolarBoundary* result, std::string* error);

}  // namespace lidar_traversability
}  // namespace apollo
