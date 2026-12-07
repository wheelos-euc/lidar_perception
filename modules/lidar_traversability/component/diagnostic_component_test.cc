// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/component/diagnostic_component.h"

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "google/protobuf/text_format.h"

#include "cyber/cyber.h"
#include "modules/lidar_traversability/component/localization_gravity_component.h"

namespace apollo {
namespace lidar_traversability {
namespace {

TraversabilityDiagnosticConfig Config() {
  TraversabilityDiagnosticConfig config;
  config.set_sensor_frame("test_lidar");
  config.set_output_channel("/test/traversability/output");
  config.set_input_is_gravity_aligned(true);
  config.set_sensor_height_m(1.73);
  config.set_min_range_m(2.7);
  config.set_max_range_m(80.0);
  config.set_max_points(10000);
  config.set_x_min_m(-20);
  config.set_x_max_m(20);
  config.set_y_min_m(-20);
  config.set_y_max_m(20);
  config.set_cell_size_m(1);
  config.set_max_slope_gradient(0.3);
  config.set_max_roughness_m(0.05);
  config.set_max_step_m(0.2);
  config.set_max_depression_depth_m(0.2);
  config.set_polar_min_range_m(2.7);
  config.set_polar_max_range_m(40);
  config.set_publish_point_indices(true);
  config.set_intensity_scale(1.0);
  return config;
}

drivers::PointCloud Cloud(double timestamp) {
  drivers::PointCloud cloud;
  cloud.set_frame_id("test_lidar");
  cloud.set_measurement_time(timestamp);
  cloud.mutable_header()->set_frame_id("test_lidar");
  cloud.mutable_header()->set_sequence_num(1);
  for (float x : {3.0F, 4.0F, 5.0F}) {
    auto* point = cloud.add_point();
    point->set_x(x);
    point->set_y(0.0F);
    point->set_z(0.5F);
    point->set_intensity(10);
  }
  return cloud;
}

CalibratedGravityDirection Gravity(double timestamp) {
  CalibratedGravityDirection gravity;
  gravity.set_sensor_frame("test_lidar");
  gravity.set_timestamp_sec(timestamp);
  gravity.set_up_x(-std::sin(0.2));
  gravity.set_up_y(0.0);
  gravity.set_up_z(std::cos(0.2));
  gravity.set_valid(true);
  gravity.set_calibration_version("test-extrinsic-v1");
  return gravity;
}

TraversabilityDiagnosticConfig TiltedConfig() {
  auto config = Config();
  config.set_input_is_gravity_aligned(false);
  config.set_gravity_channel("/test/traversability/gravity");
  config.set_max_gravity_skew_sec(0.1);
  config.set_aligned_frame("test_lidar_zup");
  return config;
}

LocalizationGravityConfig GravitySourceConfig() {
  LocalizationGravityConfig config;
  config.set_output_channel("/test/traversability/gravity");
  config.set_sensor_frame("test_lidar");
  config.set_source_module("test_localization");
  config.set_calibration_version("test-extrinsic-v1");
  config.set_imu_from_lidar_w(1.0);
  config.set_imu_from_lidar_x(0.0);
  config.set_imu_from_lidar_y(0.0);
  config.set_imu_from_lidar_z(0.0);
  config.set_quaternion_norm_tolerance(1e-6);
  config.set_source_contract_asserted(true);
  return config;
}

localization::LocalizationEstimate Localization(double timestamp) {
  localization::LocalizationEstimate input;
  input.mutable_header()->set_module_name("test_localization");
  input.set_measurement_time(timestamp);
  auto* q = input.mutable_pose()->mutable_orientation();
  q->set_qw(std::cos(0.1));
  q->set_qx(0.0);
  q->set_qy(std::sin(0.1));
  q->set_qz(0.0);
  return input;
}

TEST(LocalizationGravityAdapterTest,
     AppliesPoseAndExtrinsicAndRejectsBadInput) {
  LocalizationGravityAdapter source;
  auto config = GravitySourceConfig();
  std::string error;
  config.set_imu_from_lidar_w(std::cos(0.15));
  config.set_imu_from_lidar_x(std::sin(0.15));
  ASSERT_TRUE(source.Init(config, &error)) << error;
  auto pose = Localization(123.0);
  CalibratedGravityDirection output;
  pose.mutable_header()->set_module_name("wrong");
  EXPECT_FALSE(source.Process(pose, &output, &error));
  pose = Localization(122.9);
  pose.mutable_sensor_status()->set_imu_data_status(
      localization::IMU_DATA_ABNORMAL);
  EXPECT_FALSE(source.Process(pose, &output, &error));
  pose.clear_sensor_status();
  EXPECT_FALSE(source.Process(pose, &output, &error));
  pose = Localization(123.0);
  ASSERT_TRUE(source.Process(pose, &output, &error)) << error;
  EXPECT_NEAR(output.up_x(), -std::sin(0.2), 1e-12);
  EXPECT_NEAR(output.up_y(), std::sin(0.3) * std::cos(0.2), 1e-12);
  EXPECT_NEAR(output.up_z(), std::cos(0.3) * std::cos(0.2), 1e-12);
  EXPECT_EQ(output.sensor_frame(), "test_lidar");
  EXPECT_EQ(output.calibration_version(), "test-extrinsic-v1");
  EXPECT_FALSE(source.Process(pose, &output, &error));
  pose = Localization(124.0);
  pose.mutable_pose()->mutable_orientation()->set_qw(0.0);
  EXPECT_FALSE(source.Process(pose, &output, &error));
  config.set_source_contract_asserted(false);
  EXPECT_FALSE(source.Init(config, &error));
}

TEST(DiagnosticAdapterTest, RejectsInvalidConfigurationAndFrames) {
  DiagnosticAdapter adapter;
  std::string error;
  auto config = Config();
  config.set_input_is_gravity_aligned(false);
  EXPECT_FALSE(adapter.Init(config, &error));
  config = Config();
  config.set_intensity_scale(0.0);
  EXPECT_FALSE(adapter.Init(config, &error));
  config = Config();
  ASSERT_TRUE(adapter.Init(config, &error)) << error;
  TraversabilityDiagnosticFrame output;
  output.set_point_count(77);
  auto cloud = Cloud(123.0);
  cloud.set_frame_id("wrong");
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  EXPECT_EQ(output.point_count(), 77);
  cloud = Cloud(123.0);
  cloud.mutable_point(0)->set_x(std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  EXPECT_EQ(output.point_count(), 77);
  cloud = Cloud(123.0);
  cloud.mutable_point(0)->clear_intensity();
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  EXPECT_EQ(output.point_count(), 77);
  cloud = Cloud(123.0);
  ASSERT_TRUE(adapter.Process(cloud, &output, &error)) << error;
  EXPECT_FALSE(output.coverage_available());
  EXPECT_FALSE(output.ray_band_proxy_available());
  EXPECT_EQ(output.point_count(), 3U);
  ASSERT_TRUE(output.has_surface_input_elapsed_ms());
  ASSERT_TRUE(output.has_surface_estimation_elapsed_ms());
  ASSERT_TRUE(output.has_risk_grid_elapsed_ms());
  ASSERT_TRUE(output.has_classification_elapsed_ms());
  EXPECT_LE(output.surface_input_elapsed_ms() +
                output.surface_estimation_elapsed_ms() +
                output.risk_grid_elapsed_ms() +
                output.classification_elapsed_ms(),
            output.pipeline_elapsed_ms());
  EXPECT_EQ(output.polar_bin_count(), 360U);
  ASSERT_EQ(output.polar_hits_size(), 1);
  EXPECT_EQ(output.polar_hits(0).bin(), 180U);
  EXPECT_FLOAT_EQ(output.polar_hits(0).distance_m(), 3.0F);
  EXPECT_EQ(output.polar_hits(0).source_point_index(), 0U);
  ASSERT_GT(output.cells_size(), 0);
  EXPECT_NE(output.cells(0).risk_layers() & 1U, 0U);
  EXPECT_TRUE(output.point_indices_included());
  EXPECT_EQ(
      output.ground_point_index_size() + output.nonground_point_index_size(),
      3);
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  EXPECT_EQ(output.measurement_time_sec(), 123.0);
  cloud.set_measurement_time(122.0);
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  cloud.set_measurement_time(124.0);
  ASSERT_TRUE(adapter.Process(cloud, &output, &error)) << error;
  EXPECT_EQ(output.measurement_time_sec(), 124.0);
  TraversabilityDiagnosticFrame decoded;
  ASSERT_TRUE(decoded.ParseFromString(output.SerializeAsString()));
  EXPECT_EQ(decoded.sensor_frame(), "test_lidar");
  EXPECT_FALSE(decoded.coverage_available());
}

TEST(DiagnosticAdapterTest, AppliesConfiguredIntensityScale) {
  auto cloud = Cloud(123.0);
  cloud.clear_point();
  for (int ring = 0; ring < 12; ++ring) {
    const float radius = 3.0F + 0.4F * ring;
    for (int angle = 0; angle < 144; ++angle) {
      const float theta =
          static_cast<float>(angle) * 6.2831853071795864769F / 144.0F;
      auto* point = cloud.add_point();
      point->set_x(radius * std::cos(theta));
      point->set_y(radius * std::sin(theta));
      point->set_z(-2.6F);
      point->set_intensity(1);
    }
  }
  std::string error;
  auto config = Config();
  DiagnosticAdapter low, high;
  config.set_intensity_scale(0.1);
  ASSERT_TRUE(low.Init(config, &error)) << error;
  config.set_intensity_scale(1.0);
  ASSERT_TRUE(high.Init(config, &error)) << error;
  TraversabilityDiagnosticFrame low_output, high_output;
  ASSERT_TRUE(low.Process(cloud, &low_output, &error)) << error;
  ASSERT_TRUE(high.Process(cloud, &high_output, &error)) << error;
  EXPECT_NE(low_output.ground_point_index_size(),
            high_output.ground_point_index_size());
  EXPECT_DOUBLE_EQ(low_output.intensity_scale(), 0.1);
  EXPECT_DOUBLE_EQ(high_output.intensity_scale(), 1.0);
}

TEST(DiagnosticAdapterTest, MatchesGravityAndRotatesGeometryAndPolarHits) {
  DiagnosticAdapter adapter;
  auto config = TiltedConfig();
  std::string error;
  ASSERT_TRUE(adapter.Init(config, &error)) << error;
  const auto cloud = Cloud(123.05);
  auto gravity = Gravity(122.0);
  TraversabilityDiagnosticFrame output;
  output.set_point_count(77);
  EXPECT_FALSE(adapter.Process(cloud, &output, &error, &gravity));
  EXPECT_EQ(output.point_count(), 77);
  gravity = Gravity(123.0);
  gravity.set_sensor_frame("wrong");
  EXPECT_FALSE(adapter.Process(cloud, &output, &error, &gravity));
  gravity = Gravity(123.0);
  gravity.set_up_x(0.0);
  gravity.set_up_z(-1.0);
  EXPECT_FALSE(adapter.Process(cloud, &output, &error, &gravity));
  EXPECT_FALSE(adapter.Process(cloud, &output, &error));
  gravity = Gravity(123.0);
  ASSERT_TRUE(adapter.Process(cloud, &output, &error, &gravity)) << error;
  EXPECT_FALSE(output.input_is_gravity_aligned());
  EXPECT_TRUE(output.gravity_alignment_applied());
  EXPECT_EQ(output.sensor_frame(), "test_lidar");
  EXPECT_EQ(output.geometry_frame(), "test_lidar_zup");
  EXPECT_EQ(output.gravity_calibration_version(), "test-extrinsic-v1");
  ASSERT_EQ(output.rotation_wxyz_size(), 4);
  EXPECT_NEAR(output.rotation_wxyz(0), std::cos(0.1), 1e-12);
  EXPECT_NEAR(output.rotation_wxyz(2), std::sin(0.1), 1e-12);
  ASSERT_EQ(output.polar_hits_size(), 1);
  EXPECT_EQ(output.polar_hits(0).source_point_index(), 0U);
  EXPECT_NEAR(output.polar_hits(0).distance_m(),
              3.0 * std::cos(0.2) + 0.5 * std::sin(0.2), 1e-6);
  EXPECT_FALSE(output.coverage_available());
}

template <typename Predicate>
bool Wait(Predicate predicate) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

TEST(DiagnosticComponentTest, PublishesDiagnosticOnCyberChannels) {
  const char* temp_dir = std::getenv("TEST_TMPDIR");
  ASSERT_NE(temp_dir, nullptr);
  const std::string channel =
      "/test/lidar_traversability_" + std::to_string(getpid());
  auto config = Config();
  config.set_output_channel(channel + "/diagnostic");
  std::string text;
  ASSERT_TRUE(google::protobuf::TextFormat::PrintToString(config, &text));
  std::string path = std::string(temp_dir) + "/traversability-XXXXXX";
  const int descriptor = mkstemp(path.data());
  ASSERT_GE(descriptor, 0);
  close(descriptor);
  {
    std::ofstream file(path);
    file << text;
    ASSERT_TRUE(file.good());
  }
  auto component = std::make_shared<TraversabilityDiagnosticComponent>();
  cyber::proto::ComponentConfig component_config;
  component_config.set_name("traversability_fixture_" +
                            std::to_string(getpid()));
  component_config.set_config_file_path(path);
  component_config.add_readers()->set_channel(channel + "/cloud");
  ASSERT_TRUE(component->Initialize(component_config));
  auto node =
      cyber::CreateNode("traversability_io_" + std::to_string(getpid()));
  ASSERT_NE(node, nullptr);
  std::mutex mutex;
  std::vector<TraversabilityDiagnosticFrame> outputs;
  auto reader = node->CreateReader<TraversabilityDiagnosticFrame>(
      config.output_channel(),
      [&](const std::shared_ptr<TraversabilityDiagnosticFrame>& frame) {
        std::lock_guard<std::mutex> lock(mutex);
        outputs.push_back(*frame);
      });
  auto writer = node->CreateWriter<drivers::PointCloud>(channel + "/cloud");
  ASSERT_NE(reader, nullptr);
  ASSERT_NE(writer, nullptr);
  ASSERT_TRUE(Wait([&] { return writer->HasReader() && reader->HasWriter(); }));
  ASSERT_TRUE(writer->Write(std::make_shared<drivers::PointCloud>(Cloud(123))));
  ASSERT_TRUE(Wait([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return outputs.size() == 1;
  }));
  component->Shutdown();
  reader->Shutdown();
  ASSERT_EQ(std::remove(path.c_str()), 0);
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_EQ(outputs.size(), 1U);
  EXPECT_EQ(outputs[0].sensor_frame(), "test_lidar");
  EXPECT_EQ(outputs[0].measurement_time_sec(), 123.0);
  EXPECT_FALSE(outputs[0].coverage_available());
  EXPECT_EQ(outputs[0].polar_bin_count(), 360U);
  EXPECT_GT(outputs[0].adapter_elapsed_ms(), 0.0);
}

TEST(DiagnosticComponentTest, AlignsFromLocalizationThroughCyberChannels) {
  const char* temp_dir = std::getenv("TEST_TMPDIR");
  ASSERT_NE(temp_dir, nullptr);
  const std::string channel =
      "/test/lidar_traversability_gravity_" + std::to_string(getpid());
  auto config = TiltedConfig();
  config.set_output_channel(channel + "/diagnostic");
  config.set_gravity_channel(channel + "/gravity");
  std::string text;
  ASSERT_TRUE(google::protobuf::TextFormat::PrintToString(config, &text));
  std::string path = std::string(temp_dir) + "/traversability-gravity-XXXXXX";
  const int descriptor = mkstemp(path.data());
  ASSERT_GE(descriptor, 0);
  close(descriptor);
  {
    std::ofstream file(path);
    file << text;
    ASSERT_TRUE(file.good());
  }
  auto gravity_config = GravitySourceConfig();
  gravity_config.set_output_channel(channel + "/gravity");
  ASSERT_TRUE(
      google::protobuf::TextFormat::PrintToString(gravity_config, &text));
  std::string source_path =
      std::string(temp_dir) + "/localization-gravity-XXXXXX";
  const int source_descriptor = mkstemp(source_path.data());
  ASSERT_GE(source_descriptor, 0);
  close(source_descriptor);
  {
    std::ofstream file(source_path);
    file << text;
    ASSERT_TRUE(file.good());
  }
  auto source = std::make_shared<LocalizationGravityComponent>();
  cyber::proto::ComponentConfig source_config;
  source_config.set_name("localization_gravity_fixture_" +
                         std::to_string(getpid()));
  source_config.set_config_file_path(source_path);
  source_config.add_readers()->set_channel(channel + "/localization");
  ASSERT_TRUE(source->Initialize(source_config));
  auto component = std::make_shared<TraversabilityDiagnosticComponent>();
  cyber::proto::ComponentConfig component_config;
  component_config.set_name("traversability_gravity_fixture_" +
                            std::to_string(getpid()));
  component_config.set_config_file_path(path);
  component_config.add_readers()->set_channel(channel + "/cloud");
  ASSERT_TRUE(component->Initialize(component_config));
  auto node = cyber::CreateNode("traversability_gravity_io_" +
                                std::to_string(getpid()));
  ASSERT_NE(node, nullptr);
  std::mutex mutex;
  std::vector<TraversabilityDiagnosticFrame> outputs;
  bool invalidation_seen = false;
  auto reader = node->CreateReader<TraversabilityDiagnosticFrame>(
      config.output_channel(),
      [&](const std::shared_ptr<TraversabilityDiagnosticFrame>& frame) {
        std::lock_guard<std::mutex> lock(mutex);
        outputs.push_back(*frame);
      });
  auto gravity_observer = node->CreateReader<CalibratedGravityDirection>(
      channel + "/gravity",
      [&](const std::shared_ptr<CalibratedGravityDirection>& gravity) {
        std::lock_guard<std::mutex> lock(mutex);
        invalidation_seen =
            invalidation_seen || (gravity->has_valid() && !gravity->valid());
      });
  auto cloud_writer =
      node->CreateWriter<drivers::PointCloud>(channel + "/cloud");
  auto localization_writer =
      node->CreateWriter<localization::LocalizationEstimate>(channel +
                                                             "/localization");
  auto gravity_probe =
      node->CreateWriter<CalibratedGravityDirection>(channel + "/gravity");
  ASSERT_NE(reader, nullptr);
  ASSERT_NE(gravity_observer, nullptr);
  ASSERT_NE(cloud_writer, nullptr);
  ASSERT_NE(localization_writer, nullptr);
  ASSERT_NE(gravity_probe, nullptr);
  ASSERT_TRUE(Wait([&] {
    return cloud_writer->HasReader() && localization_writer->HasReader() &&
           gravity_probe->HasReader() && reader->HasWriter() &&
           gravity_observer->HasWriter();
  }));
  ASSERT_TRUE(localization_writer->Write(
      std::make_shared<localization::LocalizationEstimate>(
          Localization(123.0))));
  bool write_failed = false;
  ASSERT_TRUE(Wait([&] {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!outputs.empty()) {
        return true;
      }
    }
    if (!cloud_writer->Write(
            std::make_shared<drivers::PointCloud>(Cloud(123.05)))) {
      write_failed = true;
    }
    return false;
  }));
  ASSERT_FALSE(write_failed);
  auto bad_localization = Localization(124.0);
  bad_localization.mutable_sensor_status()->set_imu_data_status(
      localization::IMU_DATA_ABNORMAL);
  ASSERT_TRUE(localization_writer->Write(
      std::make_shared<localization::LocalizationEstimate>(bad_localization)));
  ASSERT_TRUE(Wait([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return invalidation_seen;
  }));
  int attempt = 0;
  ASSERT_TRUE(Wait([&] {
    const double timestamp = 123.051 + 0.00001 * attempt++;
    return !component->Process(
        std::make_shared<drivers::PointCloud>(Cloud(timestamp)));
  }));
  component->Shutdown();
  source->Shutdown();
  reader->Shutdown();
  gravity_observer->Shutdown();
  ASSERT_EQ(std::remove(path.c_str()), 0);
  ASSERT_EQ(std::remove(source_path.c_str()), 0);
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_GE(outputs.size(), 1U);
  EXPECT_TRUE(outputs[0].gravity_alignment_applied());
  EXPECT_EQ(outputs[0].geometry_frame(), "test_lidar_zup");
  EXPECT_EQ(outputs[0].gravity_timestamp_sec(), 123.0);
  EXPECT_EQ(outputs[0].gravity_calibration_version(), "test-extrinsic-v1");
  ASSERT_EQ(outputs[0].rotation_wxyz_size(), 4);
  EXPECT_NEAR(outputs[0].rotation_wxyz(2), std::sin(0.1), 1e-12);
}

TEST(DiagnosticAdapterTest, SupportsDecoupledVisibilityAndRadialCurbModes) {
  auto config = Config();
  config.set_gate_ground_with_surface(true);
  config.set_all_point_obstacle_risk(true);
  config.set_min_obstacle_height_m(0.15);
  config.set_max_obstacle_height_m(2.5);
  config.set_enable_visibility_coverage(true);
  auto* curb = config.mutable_curb();
  curb->set_min_height_m(0.08);
  curb->set_max_height_m(0.25);
  curb->set_min_vertical_span_m(0.03);
  curb->set_max_abs_normal_z(0.35);
  curb->set_max_plane_eigenvalue_ratio(0.2);
  curb->set_line_inlier_distance_m(0.25);
  curb->set_max_line_gap_m(1.5);
  curb->set_min_line_length_m(1.5);
  curb->set_min_face_points(2);
  curb->set_min_line_points(3);
  curb->set_max_candidates(512);
  curb->set_ransac_iterations(32);
  curb->set_mode("bad_mode");

  DiagnosticAdapter adapter;
  std::string error;
  EXPECT_FALSE(adapter.Init(config, &error));
  curb->set_mode("radial_step_polyline");
  ASSERT_TRUE(adapter.Init(config, &error)) << error;

  auto cloud = Cloud(123.0);
  cloud.clear_point();
  for (int ring = 0; ring < 14; ++ring) {
    const float radius = 3.0F + 0.5F * ring;
    for (int angle = 0; angle < 72; ++angle) {
      const float theta =
          static_cast<float>(angle) * 6.2831853071795864769F / 72.0F;
      auto* point = cloud.add_point();
      point->set_x(radius * std::cos(theta));
      point->set_y(radius * std::sin(theta));
      point->set_z(-1.73F);
      point->set_intensity(10);
    }
  }
  for (int angle = -8; angle <= 8; ++angle) {
    const float theta = static_cast<float>(angle) * 0.04F;
    for (float z : {-1.61F, -1.56F}) {
      auto* point = cloud.add_point();
      point->set_x(7.2F * std::cos(theta));
      point->set_y(7.2F * std::sin(theta));
      point->set_z(z);
      point->set_intensity(10);
    }
  }
  for (int angle = 0; angle < 72; ++angle) {
    const float theta =
        static_cast<float>(angle) * 6.2831853071795864769F / 72.0F;
    auto* point = cloud.add_point();
    point->set_x(16.0F * std::cos(theta));
    point->set_y(16.0F * std::sin(theta));
    point->set_z(0.5F);
    point->set_intensity(10);
  }
  TraversabilityDiagnosticFrame output;
  ASSERT_TRUE(adapter.Process(cloud, &output, &error)) << error;
  EXPECT_FALSE(output.coverage_available());
  EXPECT_TRUE(output.ray_band_proxy_available());
  EXPECT_TRUE(output.curb_diagnostic_enabled());
  EXPECT_FALSE(output.curb_candidates().empty());
  EXPECT_FALSE(output.curb_polylines().empty());
  bool saw_ray_band_proxy = false;
  for (const auto& cell : output.cells()) {
    saw_ray_band_proxy |= cell.ray_band_proxy();
    EXPECT_FALSE(cell.risk_observed());
    EXPECT_FALSE(cell.risk_constrained_candidate());
  }
  EXPECT_TRUE(saw_ray_band_proxy);
}

}  // namespace
}  // namespace lidar_traversability
}  // namespace apollo

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  if (!apollo::cyber::Init(argv[0])) {
    return 1;
  }
  const int result = RUN_ALL_TESTS();
  apollo::cyber::Clear();
  return result;
}
