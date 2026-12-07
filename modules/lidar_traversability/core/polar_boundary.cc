// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/polar_boundary.h"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace apollo {
namespace lidar_traversability {

bool ExtractPolarBoundary(const std::vector<PointXYZI>& cloud,
                          const std::vector<uint32_t>& nonground_indices,
                          float min_range, float max_range,
                          PolarBoundary* result, std::string* error) {
  const auto fail = [error](const char* message) {
    if (error != nullptr) {
      *error = message;
    }
    return false;
  };
  if (result == nullptr || !std::isfinite(min_range) ||
      !std::isfinite(max_range) || min_range < 0.0F || max_range <= min_range) {
    return fail("invalid polar boundary options or output");
  }
  constexpr double kPi = 3.14159265358979323846;
  PolarBoundary output{};
  for (uint32_t index : nonground_indices) {
    if (index >= cloud.size()) {
      return fail("polar boundary point index is out of range");
    }
    const auto& point = cloud[index];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      return fail("polar boundary point is non-finite");
    }
    const float range = std::hypot(point.x, point.y);
    if (range < min_range || range >= max_range || range == 0.0F) {
      continue;
    }
    const double angle =
        std::atan2(static_cast<double>(point.y), static_cast<double>(point.x));
    const auto ray =
        static_cast<std::size_t>((angle + kPi) * kPolarRays / (2.0 * kPi)) %
        kPolarRays;
    auto& hit = output[ray];
    if (!hit.observed || range < hit.distance) {
      hit.observed = true;
      hit.distance = range;
      hit.point_index = index;
    }
  }
  *result = std::move(output);
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
