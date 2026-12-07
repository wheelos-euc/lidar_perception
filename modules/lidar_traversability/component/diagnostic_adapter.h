// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mutex>
#include <optional>
#include <string>

#include "modules/lidar_traversability/proto/traversability_diagnostic.pb.h"
#include "wheelos_msgs/sensor_msgs/pointcloud.pb.h"

#include "modules/lidar_traversability/core/geometry_traversability.h"

namespace apollo {
namespace lidar_traversability {

class DiagnosticAdapter {
 public:
  bool Init(const TraversabilityDiagnosticConfig& config, std::string* error);
  bool Process(const drivers::PointCloud& cloud,
               TraversabilityDiagnosticFrame* result, std::string* error,
               const CalibratedGravityDirection* gravity = nullptr);

 private:
  std::mutex mutex_;
  bool initialized_ = false;
  TraversabilityDiagnosticConfig config_;
  GeometryPipelineOptions options_;
  GeometryTraversabilityPipeline pipeline_;
  std::optional<double> last_timestamp_;
};

}  // namespace lidar_traversability
}  // namespace apollo
