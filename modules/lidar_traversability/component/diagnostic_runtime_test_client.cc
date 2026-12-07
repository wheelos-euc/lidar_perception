// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "modules/lidar_traversability/proto/traversability_diagnostic.pb.h"
#include "wheelos_msgs/localization_msgs/localization.pb.h"
#include "wheelos_msgs/sensor_msgs/pointcloud.pb.h"

#include "cyber/cyber.h"

int main(int argc, char** argv) {
  if (argc != 5 || !apollo::cyber::Init(argv[0])) {
    std::cerr
        << "expected node name, localization, cloud and output channels\n";
    return 2;
  }
  auto node = apollo::cyber::CreateNode(argv[1]);
  if (node == nullptr) {
    std::cerr << "cannot create test client node\n";
    return 1;
  }
  std::mutex mutex;
  bool received = false;
  bool valid = false;
  auto reader = node->CreateReader<
      apollo::lidar_traversability::TraversabilityDiagnosticFrame>(
      argv[4],
      [&](const std::shared_ptr<
          apollo::lidar_traversability::TraversabilityDiagnosticFrame>& frame) {
        std::lock_guard<std::mutex> lock(mutex);
        received = true;
        valid = frame->gravity_alignment_applied() &&
                frame->gravity_timestamp_sec() >= 123.0 &&
                std::abs(frame->measurement_time_sec() -
                         frame->gravity_timestamp_sec()) <= 0.1 &&
                frame->geometry_frame() == "test_lidar_zup" &&
                !frame->coverage_available() && frame->point_count() == 3 &&
                frame->rotation_wxyz_size() == 4 &&
                std::abs(frame->rotation_wxyz(2) - std::sin(0.1)) < 1e-12;
      });
  auto localization_writer =
      node->CreateWriter<apollo::localization::LocalizationEstimate>(argv[2]);
  auto cloud_writer = node->CreateWriter<apollo::drivers::PointCloud>(argv[3]);
  if (reader == nullptr || localization_writer == nullptr ||
      cloud_writer == nullptr) {
    std::cerr << "cannot create test client endpoints\n";
    return 1;
  }
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline &&
         !(localization_writer->HasReader() && cloud_writer->HasReader() &&
           reader->HasWriter())) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!(localization_writer->HasReader() && cloud_writer->HasReader() &&
        reader->HasWriter())) {
    std::cerr << "component endpoints did not appear\n";
    return 1;
  }
  auto localization =
      std::make_shared<apollo::localization::LocalizationEstimate>();
  localization->mutable_header()->set_module_name("test_localization");
  auto* q = localization->mutable_pose()->mutable_orientation();
  q->set_qw(std::cos(0.1));
  q->set_qx(0.0);
  q->set_qy(std::sin(0.1));
  q->set_qz(0.0);
  auto cloud = std::make_shared<apollo::drivers::PointCloud>();
  cloud->set_frame_id("test_lidar");
  cloud->mutable_header()->set_frame_id("test_lidar");
  for (float x : {3.0F, 4.0F, 5.0F}) {
    auto* point = cloud->add_point();
    point->set_x(x);
    point->set_y(0.0F);
    point->set_z(0.5F);
    point->set_intensity(10);
  }
  int sequence = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (received) {
        break;
      }
    }
    const double timestamp = 123.0 + 0.02 * sequence++;
    auto pose_sample =
        std::make_shared<apollo::localization::LocalizationEstimate>(
            *localization);
    pose_sample->set_measurement_time(timestamp);
    auto cloud_sample = std::make_shared<apollo::drivers::PointCloud>(*cloud);
    cloud_sample->set_measurement_time(timestamp + 0.01);
    if (!localization_writer->Write(pose_sample) ||
        !cloud_writer->Write(cloud_sample)) {
      std::cerr << "cannot publish synthetic inputs\n";
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  reader->Shutdown();
  std::lock_guard<std::mutex> lock(mutex);
  if (!received || !valid) {
    std::cerr << "missing or invalid cross-process diagnostic frame\n";
    return 1;
  }
  return 0;
}
