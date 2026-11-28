#include "modules/costmap/costmap.h"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

using perception::CostmapConfig;
using perception::LiteCostmap2D;
using perception::Point3D;
using perception::Pose2D;

CostmapConfig config() {
  CostmapConfig cfg;
  cfg.resolution = 0.1;
  cfg.size_x = 40;
  cfg.size_y = 40;
  cfg.angle_bins = 360;
  cfg.inscribed_radius = 0.0;
  cfg.inflation_radius = 0.0;
  return cfg;
}

uint8_t costAt(const LiteCostmap2D& map, double x, double y) {
  int mx = 0;
  int my = 0;
  if (!map.worldToMap(x, y, mx, my)) {
    throw std::runtime_error("test point outside map");
  }
  return map.getCost(mx, my);
}

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void testHitAndInflation() {
  auto cfg = config();
  cfg.inflation_radius = 0.2;
  cfg.inscribed_radius = 0.1;
  LiteCostmap2D map(cfg);
  for (int i = 0; i < 6; ++i) map.update({}, {{1.55f, 0.07f, 0.5f}});
  map.update({}, {{1.05f, 0.05f, 0.5f}});
  map.update({}, {{1.05f, 0.05f, 0.5f}});
  require(costAt(map, 1.05, 0.05) == perception::LETHAL_OBSTACLE,
          "one hit should cross the configured occupied threshold");
  require(costAt(map, 1.15, 0.05) == perception::INSCRIBED_INFLATED_OBSTACLE,
          "one-cell neighbor should be inscribed");
  require(costAt(map, 1.35, 0.35) == perception::NO_INFORMATION,
          "cell outside inflation radius should remain unknown");
}

void testInflationPreservesUnknown() {
  auto cfg = config();
  cfg.inflation_radius = 0.2;
  cfg.inscribed_radius = 0.1;
  LiteCostmap2D map(cfg);
  map.update({}, {{1.05f, 0.05f, 0.5f}});
  int x, y;
  require(map.worldToMap(1.05, 0.15, x, y), "neighbor must be in map");
  require(map.getCost(x, y) == perception::NO_INFORMATION,
          "inflation must not turn unknown into known space");
  require(map.getInflationGrid()[y * cfg.size_x + x] ==
              perception::INSCRIBED_INFLATED_OBSTACLE,
          "separate inflation layer must retain the obstacle proximity");
}

void testNearestAndHeight() {
  LiteCostmap2D map(config());
  map.update(
      {}, {{1.05f, 0.05f, 0.5f}, {1.55f, 0.07f, 0.5f}, {-1.05f, 0.05f, 0.01f}});
  require(costAt(map, 1.05, 0.05) == perception::LETHAL_OBSTACLE,
          "nearest hit must be marked");
  require(costAt(map, 1.55, 0.05) == perception::NO_INFORMATION,
          "farther hit in the same angular bin must not be marked");
  require(costAt(map, -1.05, 0.05) == perception::NO_INFORMATION,
          "height-filtered point must not be marked");
}

void testPoseAndRolling() {
  LiteCostmap2D map(config());
  const Pose2D rotated{0.0, 0.0, std::acos(-1.0) / 2.0};
  map.update(rotated, {{1.05f, 0.0f, 0.5f}});
  require(costAt(map, 0.0, 1.05) == perception::LETHAL_OBSTACLE,
          "base hit must be transformed by yaw");
  map.update({0.4, 0.0, 0.0}, {});
  require(costAt(map, 0.0, 1.05) == perception::LETHAL_OBSTACLE,
          "rolling window must preserve overlap in odom");
  require(costAt(map, 2.15, 0.05) == perception::NO_INFORMATION,
          "newly exposed cells must be unknown");
}

void testReset() {
  LiteCostmap2D map(config());
  map.update({0.4, 0.0, 0.0}, {{1.05f, 0.0f, 0.5f}});
  map.reset();
  require(map.getOriginX() == -2.0 && map.getOriginY() == -2.0,
          "reset must restore the initial origin");
  require(costAt(map, 1.45, 0.0) == perception::NO_INFORMATION,
          "reset must clear prior costs");
  for (const auto value : map.getObservations()) {
    require(value == 0, "reset must clear observation flags");
  }
  map.update({}, {{1.05f, 0.0f, 0.5f}});
  require(costAt(map, 1.05, 0.0) == perception::LETHAL_OBSTACLE,
          "map must accept observations after reset");
}

void testObservedClearing() {
  LiteCostmap2D map(config());
  map.update({}, {{1.05f, 0.0f, 0.5f}});
  for (int i = 0; i < 6; ++i) map.update({}, {{1.55f, 0.0f, 0.5f}});
  require(costAt(map, 1.05, 0.0) == perception::FREE_SPACE,
          "repeated observed rays through a former hit should clear it");
}

void testSensorOrigin() {
  auto cfg = config();
  cfg.obstacle_max_range = 0.6;
  cfg.raytrace_max_range = 1.0;
  LiteCostmap2D map(cfg);
  for (int i = 0; i < 2; ++i) {
    map.update({}, {{1.55f, 0.0f, 0.5f}}, {}, {1.0, 0.0});
  }
  require(costAt(map, 1.55, 0.0) == perception::LETHAL_OBSTACLE,
          "obstacle range must be measured from the sensor");
  require(costAt(map, 1.25, 0.0) == perception::FREE_SPACE,
          "ray should clear between sensor and hit");
  require(costAt(map, 0.55, 0.0) == perception::NO_INFORMATION,
          "ray must not clear between robot and sensor");

  LiteCostmap2D rotated(cfg);
  rotated.update({0.0, 0.0, std::acos(-1.0) / 2.0}, {{1.55f, 0.0f, 0.5f}}, {},
                 {1.0, 0.0});
  require(costAt(rotated, 0.0, 1.55) == perception::LETHAL_OBSTACLE,
          "sensor origin and point must rotate with the base");

  const auto grid = map.getMasterGrid();
  const double origin = map.getOriginX();
  bool rejected = false;
  try {
    map.update({0.4, 0.0, 0.0}, {}, {}, {100.0, 0.0});
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected && map.getOriginX() == origin && map.getMasterGrid() == grid,
          "out-of-window sensor must fail without modifying map state");
}

void testEmptyInputPreservesUnknown() {
  LiteCostmap2D map(config());
  map.update({}, {{1.05f, 0.05f, 0.5f}});
  for (int i = 0; i < 3; ++i) map.update({}, {});
  require(costAt(map, -1.05, 0.05) == perception::NO_INFORMATION,
          "empty cloud does not establish a valid free-space observation");
  require(costAt(map, 1.05, 0.05) == perception::LETHAL_OBSTACLE,
          "empty cloud must not erase a previous hit");
}

void testHitWinsOverNeighboringClearingRay() {
  auto cfg = config();
  cfg.angle_bins = 720;
  LiteCostmap2D map(cfg);
  for (int i = 0; i < 3; ++i) {
    map.update({}, {{1.05f, 0.05f, 0.5f}}, {{0.04, 1.8}});
  }
  require(costAt(map, 1.05, 0.05) == perception::LETHAL_OBSTACLE,
          "neighboring valid clearing rays must not erase a repeated hit");
}

void testExplicitClearingAndOcclusion() {
  LiteCostmap2D map(config());
  map.update({}, {{1.05f, 0.0f, 0.5f}});
  for (int i = 0; i < 6; ++i) {
    map.update({}, {}, {{0.0, 1.55}});
  }
  require(costAt(map, 1.05, 0.0) == perception::FREE_SPACE,
          "caller-validated no-return ray should clear");
  map.update({}, {{1.05f, 0.0f, 0.5f}}, {{0.0, 1.55}});
  require(costAt(map, 1.55, 0.0) == perception::FREE_SPACE,
          "observation behind a hit is retained, not newly cleared");
  LiteCostmap2D blocked(config());
  for (int i = 0; i < 3; ++i) {
    blocked.update({}, {{1.05f, 0.0f, 0.5f}}, {{0.0, 1.55}});
  }
  require(costAt(blocked, 1.55, 0.0) == perception::NO_INFORMATION,
          "same-bin clearing must not pass a hit");
}

void testClearingAppliedOncePerFrame() {
  auto cfg = config();
  cfg.angle_bins = 720;
  LiteCostmap2D map(cfg);
  map.update({}, {{1.05f, 0.05f, 0.5f}});
  map.update({}, {},
             {{0.00, 1.8}, {0.01, 1.8}, {0.02, 1.8}, {0.03, 1.8}, {0.04, 1.8}});
  require(costAt(map, 1.05, 0.05) == perception::LETHAL_OBSTACLE,
          "overlapping rays must apply only one miss per frame");
}

void testMissEndpointClears() {
  auto cfg = config();
  cfg.raytrace_max_range = 1.05;
  LiteCostmap2D map(cfg);
  map.update({}, {{1.02f, 0.0f, 0.5f}});
  for (int i = 0; i < 8; ++i) map.update({}, {{2.5f, 0.0f, 0.5f}});
  require(costAt(map, 1.02, 0.0) == perception::FREE_SPACE,
          "maximum-range miss endpoint should be cleared");
}

void testUnmarkedReturnEndpointRemainsUnknown() {
  auto cfg = config();
  cfg.obstacle_max_range = 0.9;
  LiteCostmap2D map(cfg);
  for (int i = 0; i < 3; ++i) map.update({}, {{1.05f, 0.0f, 0.5f}});
  require(costAt(map, 1.05, 0.0) == perception::NO_INFORMATION,
          "an unmarked real return must not become free");
  require(costAt(map, 0.85, 0.0) == perception::FREE_SPACE,
          "cells before an unmarked real return should clear");
}

void testHitBeyondClearRange() {
  auto cfg = config();
  cfg.obstacle_max_range = 2.0;
  cfg.raytrace_max_range = 1.0;
  LiteCostmap2D map(cfg);
  map.update({}, {{1.55f, 0.0f, 0.5f}});
  require(costAt(map, 1.55, 0.0) == perception::LETHAL_OBSTACLE,
          "obstacle marking range must be independent of clearing range");
  require(costAt(map, 1.25, 0.0) == perception::NO_INFORMATION,
          "space beyond the clearing range must remain unknown");
}

void testFootprintAfterInflation() {
  auto cfg = config();
  cfg.inscribed_radius = 0.25;
  cfg.inflation_radius = 0.65;
  LiteCostmap2D map(cfg);
  map.update({}, {{0.45f, 0.0f, 0.5f}});
  require(costAt(map, 0.45, 0.0) == perception::LETHAL_OBSTACLE,
          "test obstacle must survive footprint clearing");
  require(costAt(map, 0.0, 0.0) == perception::FREE_SPACE,
          "inflation should not overwrite cleared robot center");
}

void testFootprintDoesNotClearOutsideRadius() {
  auto cfg = config();
  cfg.inscribed_radius = 0.25;
  LiteCostmap2D map(cfg);
  map.update({}, {{0.35f, 0.0f, 0.5f}});
  require(costAt(map, 0.35, 0.0) == perception::LETHAL_OBSTACLE,
          "hit outside the robot radius should not be cleared");
}

void testClippedMissEndpoint() {
  LiteCostmap2D map(config());
  for (int i = 0; i < 3; ++i) map.update({}, {}, {{0.0, 8.0}});
  require(costAt(map, 1.95, 0.0) == perception::FREE_SPACE,
          "clipped free ray must clear the boundary cell");
}

void testInvalidInputs() {
  auto cfg = config();
  cfg.angle_bins = 0;
  bool rejected = false;
  try {
    LiteCostmap2D invalid(cfg);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, "invalid config must be rejected");
  LiteCostmap2D map(config());
  const float nan = std::numeric_limits<float>::quiet_NaN();
  map.update({}, {{nan, 0.0f, 0.5f}, {1.0f, 0.0f, nan}});
  require(costAt(map, 1.05, 0.0) == perception::NO_INFORMATION,
          "non-finite point coordinates must not produce an observation");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"hit and inflation", testHitAndInflation},
      {"inflation preserves unknown", testInflationPreservesUnknown},
      {"nearest and height", testNearestAndHeight},
      {"pose and rolling", testPoseAndRolling},
      {"reset", testReset},
      {"observed clearing", testObservedClearing},
      {"calibrated sensor origin", testSensorOrigin},
      {"empty input preserves unknown", testEmptyInputPreservesUnknown},
      {"hit wins over neighboring ray", testHitWinsOverNeighboringClearingRay},
      {"explicit clearing and occlusion", testExplicitClearingAndOcclusion},
      {"clearing applied once per frame", testClearingAppliedOncePerFrame},
      {"miss endpoint clears", testMissEndpointClears},
      {"unmarked return endpoint", testUnmarkedReturnEndpointRemainsUnknown},
      {"hit beyond clear range", testHitBeyondClearRange},
      {"footprint after inflation", testFootprintAfterInflation},
      {"footprint outside radius", testFootprintDoesNotClearOutsideRadius},
      {"clipped miss endpoint", testClippedMissEndpoint},
      {"invalid inputs", testInvalidInputs},
  };
  int failures = 0;
  for (const auto& test : tests) {
    try {
      test.second();
      std::cout << "PASS " << test.first << '\n';
    } catch (const std::exception& e) {
      ++failures;
      std::cout << "FAIL " << test.first << ": " << e.what() << '\n';
    }
  }
  std::cout << tests.size() - failures << "/" << tests.size() << " passed\n";
  return failures == 0 ? 0 : 1;
}
