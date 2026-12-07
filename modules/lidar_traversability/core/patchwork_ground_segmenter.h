// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace patchwork {
class PatchWorkpp;
}

namespace apollo {
namespace lidar_traversability {

struct PointXYZI {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};

struct PatchPlane {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float normal_x = 0.0F;
  float normal_y = 0.0F;
  float normal_z = 0.0F;
};

struct PatchworkOptions {
  double sensor_height = 1.73;
  double min_range = 2.7;
  double max_range = 80.0;
  std::size_t max_points = 300000;
};

struct GroundSegmentationResult {
  std::vector<uint32_t> ground_indices;
  std::vector<uint32_t> nonground_indices;
  std::vector<PatchPlane> local_planes;
  double elapsed_ms = 0.0;
};

class PatchworkGroundSegmenter {
 public:
  PatchworkGroundSegmenter();
  ~PatchworkGroundSegmenter();
  bool Init(const PatchworkOptions& options, std::string* error);
  bool Segment(const std::vector<PointXYZI>& cloud,
               GroundSegmentationResult* result, std::string* error);

 private:
  PatchworkOptions options_;
  std::unique_ptr<patchwork::PatchWorkpp> patchwork_;
};

}  // namespace lidar_traversability
}  // namespace apollo
