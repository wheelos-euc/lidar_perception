// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "Eigen/Geometry"

#include "modules/lidar_traversability/proto/traversability_diagnostic.pb.h"
#include "wheelos_msgs/localization_msgs/localization.pb.h"

#include "cyber/component/component.h"

namespace apollo {
namespace lidar_traversability {

class LocalizationGravityAdapter {
 public:
  bool Init(const LocalizationGravityConfig& config, std::string* error);
  bool Process(const localization::LocalizationEstimate& input,
               CalibratedGravityDirection* output, std::string* error);

 private:
  LocalizationGravityConfig config_;
  Eigen::Quaterniond imu_from_lidar_ = Eigen::Quaterniond::Identity();
  std::optional<double> last_timestamp_;
  bool initialized_ = false;
};

class LocalizationGravityComponent final
    : public cyber::Component<localization::LocalizationEstimate> {
 public:
  bool Init() override;
  bool Proc(const std::shared_ptr<localization::LocalizationEstimate>& input)
      override;

 private:
  LocalizationGravityAdapter adapter_;
  std::string sensor_frame_;
  std::mutex mutex_;
  std::shared_ptr<cyber::Writer<CalibratedGravityDirection>> writer_;
};

CYBER_REGISTER_COMPONENT(LocalizationGravityComponent)

}  // namespace lidar_traversability
}  // namespace apollo
