// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/patchwork_ground_segmenter.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "patchwork/patchworkpp.h"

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

PatchworkGroundSegmenter::PatchworkGroundSegmenter() = default;

PatchworkGroundSegmenter::~PatchworkGroundSegmenter() = default;

bool PatchworkGroundSegmenter::Init(const PatchworkOptions& options,
                                    std::string* error) {
  patchwork_.reset();
  if (!std::isfinite(options.sensor_height) || options.sensor_height <= 0.0 ||
      !std::isfinite(options.min_range) || options.min_range < 0.0 ||
      !std::isfinite(options.max_range) ||
      options.max_range <= options.min_range || options.max_points == 0 ||
      options.max_points >
          static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return Fail("invalid Patchwork++ options", error);
  }

  patchwork::Params params;
  params.verbose = false;
  params.sensor_height = options.sensor_height;
  params.min_range = options.min_range;
  params.max_range = options.max_range;
  options_ = options;
  patchwork_ = std::make_unique<patchwork::PatchWorkpp>(params);
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

bool PatchworkGroundSegmenter::Segment(const std::vector<PointXYZI>& cloud,
                                       GroundSegmentationResult* result,
                                       std::string* error) {
  if (patchwork_ == nullptr) {
    return Fail("Patchwork++ segmenter is not initialized", error);
  }
  if (result == nullptr) {
    return Fail("ground segmentation result is null", error);
  }
  if (cloud.size() > options_.max_points) {
    return Fail("point cloud exceeds the configured point limit", error);
  }
  if (cloud.size() >
      static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return Fail("point cloud indices exceed Patchwork++ limits", error);
  }
  for (const auto& point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
      return Fail("point cloud contains non-finite values", error);
    }
  }

  GroundSegmentationResult output;
  if (cloud.empty()) {
    *result = std::move(output);
    if (error != nullptr) {
      error->clear();
    }
    return true;
  }

  Eigen::MatrixXf matrix(static_cast<Eigen::Index>(cloud.size()), 4);
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    matrix.row(static_cast<Eigen::Index>(i)) << cloud[i].x, cloud[i].y,
        cloud[i].z, cloud[i].intensity;
  }

  const auto start = std::chrono::steady_clock::now();
  patchwork_->estimateGround(std::move(matrix));
  const Eigen::VectorXi ground = patchwork_->getGroundIndices();
  const Eigen::VectorXi nonground = patchwork_->getNongroundIndices();
  const Eigen::MatrixX3f centers = patchwork_->getCenters();
  const Eigen::MatrixX3f normals = patchwork_->getNormals();
  const auto end = std::chrono::steady_clock::now();
  output.elapsed_ms =
      std::chrono::duration<double, std::milli>(end - start).count();

  if (centers.rows() != normals.rows()) {
    return Fail("Patchwork++ returned mismatched plane geometry", error);
  }
  output.local_planes.reserve(static_cast<std::size_t>(centers.rows()));
  for (Eigen::Index i = 0; i < centers.rows(); ++i) {
    PatchPlane plane;
    plane.x = centers(i, 0);
    plane.y = centers(i, 1);
    plane.z = centers(i, 2);
    plane.normal_x = normals(i, 0);
    plane.normal_y = normals(i, 1);
    plane.normal_z = normals(i, 2);
    if (!std::isfinite(plane.x) || !std::isfinite(plane.y) ||
        !std::isfinite(plane.z) || !std::isfinite(plane.normal_x) ||
        !std::isfinite(plane.normal_y) || !std::isfinite(plane.normal_z)) {
      return Fail("Patchwork++ returned non-finite plane geometry", error);
    }
    output.local_planes.push_back(plane);
  }

  std::vector<uint8_t> assigned(cloud.size(), 0);
  const auto append_indices = [&](const Eigen::VectorXi& indices,
                                  std::vector<uint32_t>* destination) {
    destination->reserve(static_cast<std::size_t>(indices.size()));
    for (Eigen::Index i = 0; i < indices.size(); ++i) {
      const int index = indices[i];
      if (index < 0 || static_cast<std::size_t>(index) >= cloud.size() ||
          assigned[static_cast<std::size_t>(index)] != 0) {
        return false;
      }
      assigned[static_cast<std::size_t>(index)] = 1;
      destination->push_back(static_cast<uint32_t>(index));
    }
    return true;
  };
  if (!append_indices(ground, &output.ground_indices) ||
      !append_indices(nonground, &output.nonground_indices)) {
    return Fail("Patchwork++ returned invalid or duplicate point indices",
                error);
  }
  for (uint8_t is_assigned : assigned) {
    if (is_assigned == 0) {
      return Fail("Patchwork++ did not classify every input point", error);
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
