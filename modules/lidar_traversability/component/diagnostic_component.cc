// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/component/diagnostic_component.h"

#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "cyber/common/log.h"

namespace apollo {
namespace lidar_traversability {

bool TraversabilityDiagnosticComponent::Init() {
  std::string error;
  if (!GetProtoConfig(&config_) || !adapter_.Init(config_, &error)) {
    AERROR << "Invalid traversability diagnostic configuration: " << error;
    return false;
  }
  if (!config_.input_is_gravity_aligned()) {
    std::weak_ptr<TraversabilityDiagnosticComponent> self =
        std::dynamic_pointer_cast<TraversabilityDiagnosticComponent>(
            shared_from_this());
    gravity_reader_ = node_->CreateReader<CalibratedGravityDirection>(
        config_.gravity_channel(),
        [self](const std::shared_ptr<CalibratedGravityDirection>& sample) {
          auto component = self.lock();
          if (component == nullptr) {
            return;
          }
          if (sample != nullptr && sample->has_sensor_frame() &&
              sample->sensor_frame() == component->config_.sensor_frame() &&
              sample->has_valid() && !sample->valid()) {
            std::lock_guard<std::mutex> lock(component->gravity_mutex_);
            component->gravity_samples_.clear();
            AWARN << "Calibrated gravity source invalidated";
            return;
          }
          if (sample == nullptr || !sample->has_timestamp_sec() ||
              !std::isfinite(sample->timestamp_sec()) ||
              sample->timestamp_sec() <= 0.0 || !sample->has_sensor_frame() ||
              sample->sensor_frame() != component->config_.sensor_frame() ||
              !sample->has_valid() || !sample->valid() ||
              !sample->has_calibration_version() ||
              sample->calibration_version().empty() || !sample->has_up_x() ||
              !sample->has_up_y() || !sample->has_up_z() ||
              !std::isfinite(sample->up_x()) ||
              !std::isfinite(sample->up_y()) ||
              !std::isfinite(sample->up_z()) ||
              !std::isfinite(
                  std::hypot(sample->up_x(), sample->up_y(), sample->up_z())) ||
              std::hypot(sample->up_x(), sample->up_y(), sample->up_z()) <
                  1e-12) {
            AWARN << "Rejected invalid calibrated gravity sample";
            return;
          }
          std::lock_guard<std::mutex> lock(component->gravity_mutex_);
          if (!component->gravity_samples_.empty() &&
              sample->timestamp_sec() <=
                  component->gravity_samples_.back()->timestamp_sec()) {
            AWARN << "Rejected non-increasing calibrated gravity sample";
            return;
          }
          if (component->gravity_samples_.size() == 128) {
            component->gravity_samples_.pop_front();
          }
          component->gravity_samples_.push_back(sample);
        });
    if (gravity_reader_ == nullptr) {
      AERROR << "Cannot create calibrated gravity reader";
      return false;
    }
  }
  writer_ = node_->CreateWriter<TraversabilityDiagnosticFrame>(
      config_.output_channel());
  if (writer_ == nullptr) {
    AERROR << "Cannot create traversability diagnostic writer";
    return false;
  }
  return true;
}

void TraversabilityDiagnosticComponent::Clear() {
  cyber::Component<drivers::PointCloud>::Clear();
  if (gravity_reader_ != nullptr) {
    gravity_reader_->Shutdown();
  }
}

bool TraversabilityDiagnosticComponent::Proc(
    const std::shared_ptr<drivers::PointCloud>& cloud) {
  std::lock_guard<std::mutex> lock(process_mutex_);
  if (cloud == nullptr || writer_ == nullptr) {
    AERROR << "Traversability diagnostic received null input or writer";
    return false;
  }
  auto output = std::make_shared<TraversabilityDiagnosticFrame>();
  std::string error;
  std::shared_ptr<const CalibratedGravityDirection> gravity;
  if (!config_.input_is_gravity_aligned()) {
    std::lock_guard<std::mutex> gravity_lock(gravity_mutex_);
    double best = std::numeric_limits<double>::infinity();
    for (const auto& candidate : gravity_samples_) {
      const double skew =
          std::abs(candidate->timestamp_sec() - cloud->measurement_time());
      if (std::isfinite(skew) && skew <= config_.max_gravity_skew_sec() &&
          skew < best) {
        best = skew;
        gravity = candidate;
      }
    }
    if (gravity == nullptr) {
      AERROR << "No calibrated gravity sample within configured skew";
      return false;
    }
  }
  if (!adapter_.Process(*cloud, output.get(), &error, gravity.get())) {
    AERROR << "Traversability diagnostic rejected input: " << error;
    return false;
  }
  if (!writer_->Write(output)) {
    AERROR << "Traversability diagnostic publication failed";
    return false;
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
