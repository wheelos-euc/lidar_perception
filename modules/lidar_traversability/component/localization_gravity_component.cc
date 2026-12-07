// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/component/localization_gravity_component.h"

#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "cyber/common/log.h"

namespace apollo {
namespace lidar_traversability {
namespace {

bool Fail(const std::string& message, std::string* error) {
  if (error != nullptr) {
    *error = message;
  }
  return false;
}

bool IsUnitQuaternion(const Eigen::Quaterniond& quaternion, double tolerance) {
  const double norm = quaternion.coeffs().stableNorm();
  return quaternion.coeffs().allFinite() && std::isfinite(norm) &&
         std::abs(norm - 1.0) <= tolerance;
}

}  // namespace

bool LocalizationGravityAdapter::Init(const LocalizationGravityConfig& config,
                                      std::string* error) {
  initialized_ = false;
  if (!config.has_output_channel() || config.output_channel().empty() ||
      !config.has_sensor_frame() || config.sensor_frame().empty() ||
      !config.has_source_module() || config.source_module().empty() ||
      !config.has_calibration_version() ||
      config.calibration_version().empty() || !config.has_imu_from_lidar_w() ||
      !config.has_imu_from_lidar_x() || !config.has_imu_from_lidar_y() ||
      !config.has_imu_from_lidar_z() ||
      !config.has_quaternion_norm_tolerance() ||
      !std::isfinite(config.quaternion_norm_tolerance()) ||
      config.quaternion_norm_tolerance() < 0.0 ||
      config.quaternion_norm_tolerance() >= 1.0 ||
      !config.has_source_contract_asserted() ||
      !config.source_contract_asserted()) {
    return Fail("incomplete localization gravity source configuration", error);
  }
  const Eigen::Quaterniond extrinsic(
      config.imu_from_lidar_w(), config.imu_from_lidar_x(),
      config.imu_from_lidar_y(), config.imu_from_lidar_z());
  if (!IsUnitQuaternion(extrinsic, config.quaternion_norm_tolerance())) {
    return Fail("invalid IMU-from-LiDAR rotation", error);
  }
  config_ = config;
  imu_from_lidar_ = extrinsic.normalized();
  last_timestamp_.reset();
  initialized_ = true;
  return true;
}

bool LocalizationGravityAdapter::Process(
    const localization::LocalizationEstimate& input,
    CalibratedGravityDirection* output, std::string* error) {
  if (!initialized_ || output == nullptr || !input.has_header() ||
      !input.header().has_module_name() ||
      input.header().module_name() != config_.source_module() ||
      !input.has_measurement_time() ||
      !std::isfinite(input.measurement_time()) ||
      input.measurement_time() <= 0.0 ||
      (last_timestamp_.has_value() &&
       input.measurement_time() <= *last_timestamp_)) {
    return Fail("invalid localization source or timestamp", error);
  }
  last_timestamp_ = input.measurement_time();
  if (!input.has_pose() || !input.pose().has_orientation()) {
    return Fail("localization pose is incomplete", error);
  }
  if ((input.has_msf_status() && input.msf_status().has_msf_running_status() &&
       input.msf_status().msf_running_status() >=
           localization::MSF_NOSOL_LIDAR_GNSS) ||
      (input.has_sensor_status() &&
       ((input.sensor_status().has_imu_delay_status() &&
         input.sensor_status().imu_delay_status() !=
             localization::IMU_DELAY_NORMAL) ||
        (input.sensor_status().has_imu_missing_status() &&
         input.sensor_status().imu_missing_status() !=
             localization::IMU_MISSING_NORMAL) ||
        (input.sensor_status().has_imu_data_status() &&
         input.sensor_status().imu_data_status() !=
             localization::IMU_DATA_NORMAL)))) {
    return Fail("localization explicitly reports unavailable or abnormal IMU",
                error);
  }
  const auto& input_rotation = input.pose().orientation();
  if (!input_rotation.has_qw() || !input_rotation.has_qx() ||
      !input_rotation.has_qy() || !input_rotation.has_qz()) {
    return Fail("localization orientation is incomplete", error);
  }
  const Eigen::Quaterniond world_from_imu(
      input_rotation.qw(), input_rotation.qx(), input_rotation.qy(),
      input_rotation.qz());
  if (!IsUnitQuaternion(world_from_imu, config_.quaternion_norm_tolerance())) {
    return Fail("localization orientation is invalid", error);
  }
  const Eigen::Vector3d up =
      (world_from_imu.normalized() * imu_from_lidar_).conjugate() *
      Eigen::Vector3d::UnitZ();
  CalibratedGravityDirection result;
  result.set_sensor_frame(config_.sensor_frame());
  result.set_timestamp_sec(input.measurement_time());
  result.set_up_x(up.x());
  result.set_up_y(up.y());
  result.set_up_z(up.z());
  result.set_valid(true);
  result.set_calibration_version(config_.calibration_version());
  *output = std::move(result);
  return true;
}

bool LocalizationGravityComponent::Init() {
  LocalizationGravityConfig config;
  std::string error;
  if (!GetProtoConfig(&config) || !adapter_.Init(config, &error)) {
    AERROR << "Invalid localization gravity configuration: " << error;
    return false;
  }
  sensor_frame_ = config.sensor_frame();
  writer_ =
      node_->CreateWriter<CalibratedGravityDirection>(config.output_channel());
  if (writer_ == nullptr) {
    AERROR << "Cannot create localization gravity writer";
    return false;
  }
  return true;
}

bool LocalizationGravityComponent::Proc(
    const std::shared_ptr<localization::LocalizationEstimate>& input) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (input == nullptr || writer_ == nullptr) {
    AERROR << "Localization gravity received null input or writer";
    return false;
  }
  auto output = std::make_shared<CalibratedGravityDirection>();
  std::string error;
  if (!adapter_.Process(*input, output.get(), &error)) {
    AERROR << "Localization gravity rejected input: " << error;
    output->set_sensor_frame(sensor_frame_);
    output->set_valid(false);
    if (!writer_->Write(output)) {
      AERROR << "Localization gravity invalidation publication failed";
    }
    return false;
  }
  if (!writer_->Write(output)) {
    AERROR << "Localization gravity publication failed";
    return false;
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
