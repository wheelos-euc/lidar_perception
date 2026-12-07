// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <deque>
#include <memory>
#include <mutex>

#include "cyber/component/component.h"
#include "modules/lidar_traversability/component/diagnostic_adapter.h"

namespace apollo {
namespace lidar_traversability {

class TraversabilityDiagnosticComponent final
    : public cyber::Component<drivers::PointCloud> {
 public:
  bool Init() override;
  bool Proc(const std::shared_ptr<drivers::PointCloud>& cloud) override;

 private:
  void Clear() override;
  TraversabilityDiagnosticConfig config_;
  DiagnosticAdapter adapter_;
  std::mutex process_mutex_;
  std::mutex gravity_mutex_;
  std::deque<std::shared_ptr<const CalibratedGravityDirection>>
      gravity_samples_;
  std::shared_ptr<cyber::Reader<CalibratedGravityDirection>> gravity_reader_;
  std::shared_ptr<cyber::Writer<TraversabilityDiagnosticFrame>> writer_;
};

CYBER_REGISTER_COMPONENT(TraversabilityDiagnosticComponent)

}  // namespace lidar_traversability
}  // namespace apollo
