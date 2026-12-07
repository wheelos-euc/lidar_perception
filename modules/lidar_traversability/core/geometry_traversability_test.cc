// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/core/geometry_traversability.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "modules/lidar_traversability/core/polar_boundary.h"

namespace apollo {
namespace lidar_traversability {
namespace {

GeometryPipelineOptions Options() {
  GeometryPipelineOptions options;
  options.surface.x_min = -20.0;
  options.surface.x_max = 20.0;
  options.surface.y_min = -20.0;
  options.surface.y_max = 20.0;
  options.surface.cell_size = 1.0;
  options.surface.expected_ground_z = -1.73;
  options.surface.min_anchor_points = 3;
  options.surface.min_pit_floor_points = 3;
  options.limits = {0.3, 0.05, 0.2, 0.2};
  return options;
}

std::vector<PointXYZI> FlatCloud() {
  std::vector<PointXYZI> cloud;
  for (int ring = 0; ring < 12; ++ring) {
    const float radius = 3.0F + 0.4F * ring;
    for (int angle = 0; angle < 144; ++angle) {
      const float theta =
          static_cast<float>(angle) * 6.2831853071795864769F / 144.0F;
      cloud.push_back(
          {radius * std::cos(theta), radius * std::sin(theta), -1.73F, 0.5F});
    }
  }
  return cloud;
}

CurbDiagnosticOptions DiagnosticOptions() {
  CurbDiagnosticOptions options;
  options.min_height_m = 0.08;
  options.max_height_m = 0.25;
  options.min_vertical_span_m = 0.05;
  options.max_abs_normal_z = 0.25;
  options.max_plane_eigenvalue_ratio = 0.1;
  options.line_inlier_distance_m = 0.1;
  options.max_line_gap_m = 1.1;
  options.min_line_length_m = 2.0;
  options.min_face_points = 4;
  options.min_line_points = 3;
  options.max_candidates = 128;
  options.ransac_iterations = 64;
  return options;
}

TEST(CurbDiagnosticTest, FitsSupportedVerticalFacesWithoutInventingCoverage) {
  auto config = Options().surface;
  lidar_fusion::terrain::TerrainEstimate surface;
  surface.config = config;
  surface.nx = 40;
  surface.ny = 40;
  surface.cells.resize(surface.nx * surface.ny);
  std::vector<PointXYZI> cloud;
  std::vector<uint32_t> nonground;
  for (int x = 0; x < 6; ++x) {
    for (float y : {-2.2F, 2.2F}) {
      auto& cell = surface.cells[surface.CellId(x + 20, y < 0 ? 17 : 22)];
      cell.status = lidar_fusion::terrain::CellStatus::kSupported;
      cell.has_elevation = true;
      cell.elevation_z = 0.0;
      for (float dx : {0.1F, 0.3F}) {
        for (float z : {0.10F, 0.20F}) {
          nonground.push_back(cloud.size());
          cloud.push_back({x + dx, y, z, 1.0F});
        }
      }
    }
  }
  // An unsupported face must not become a candidate.
  for (float dx : {0.1F, 0.3F}) {
    for (float z : {0.10F, 0.20F}) {
      nonground.push_back(cloud.size());
      cloud.push_back({7.0F + dx, 2.2F, z, 1.0F});
    }
  }
  auto& sloped_cell = surface.cells[surface.CellId(27, 23)];
  sloped_cell.status = lidar_fusion::terrain::CellStatus::kSupported;
  sloped_cell.has_elevation = true;
  for (float dx : {0.1F, 0.3F}) {
    for (float dy : {0.1F, 0.3F}) {
      nonground.push_back(cloud.size());
      cloud.push_back({7.0F + dx, 3.0F + dy, 0.1F + 0.3F * (dx - 0.1F), 1.0F});
    }
  }
  CurbDiagnostic result;
  std::string error;
  ASSERT_TRUE(ExtractCurbDiagnostic(cloud, nonground, surface,
                                    DiagnosticOptions(), &result, &error))
      << error;
  ASSERT_EQ(result.candidates.size(), 12);
  ASSERT_TRUE(result.positive_y.has_value());
  ASSERT_TRUE(result.negative_y.has_value());
  for (const auto& candidate : result.candidates) {
    EXPECT_NEAR(candidate.height_m, 0.15, 1e-6);
    EXPECT_NEAR(std::abs(candidate.normal_y), 1.0, 1e-6);
    EXPECT_EQ(candidate.point_count, 4);
    EXPECT_EQ(candidate.point_indices.size(), candidate.point_count);
  }
  for (const CurbLine* line : {&*result.positive_y, &*result.negative_y}) {
    EXPECT_EQ(line->candidate_indices.size(), 6);
    EXPECT_NEAR(line->x_begin, 0.2, 1e-6);
    EXPECT_NEAR(line->x_end, 5.2, 1e-6);
    EXPECT_NEAR(std::abs(line->y_begin), 2.2, 1e-6);
  }
  auto short_gap = DiagnosticOptions();
  short_gap.max_line_gap_m = 0.5;
  ASSERT_TRUE(ExtractCurbDiagnostic(cloud, nonground, surface, short_gap,
                                    &result, &error))
      << error;
  EXPECT_EQ(result.candidates.size(), 12);
  EXPECT_FALSE(result.positive_y.has_value());
  EXPECT_FALSE(result.negative_y.has_value());
  nonground.push_back(cloud.size());
  cloud.push_back({2.2F, 2.2F, 0.5F, 1.0F});
  ASSERT_TRUE(ExtractCurbDiagnostic(cloud, nonground, surface,
                                    DiagnosticOptions(), &result, &error))
      << error;
  EXPECT_EQ(result.candidates.size(), 11);
  EXPECT_TRUE(std::none_of(result.candidates.begin(), result.candidates.end(),
                           [&surface](const auto& candidate) {
                             return candidate.cell_id == surface.CellId(22, 22);
                           }));
  auto invalid = DiagnosticOptions();
  invalid.max_candidates = 2;
  EXPECT_FALSE(ExtractCurbDiagnostic(cloud, nonground, surface, invalid,
                                     &result, &error));
  EXPECT_EQ(result.candidates.size(), 11);
  nonground.push_back(nonground.front());
  EXPECT_FALSE(ExtractCurbDiagnostic(cloud, nonground, surface,
                                     DiagnosticOptions(), &result, &error));
  EXPECT_EQ(result.candidates.size(), 11);
}

TEST(CurbDiagnosticTest, DisabledByDefaultAndExplicitlyEnabledInPipeline) {
  GeometryTraversabilityPipeline pipeline;
  std::string error;
  auto options = Options();
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;
  GeometryPipelineResult result;
  ASSERT_TRUE(pipeline.Process(FlatCloud(), &result, &error)) << error;
  EXPECT_FALSE(result.curb_diagnostic.has_value());
  options.curb_diagnostic = CurbDiagnosticOptions{};
  EXPECT_FALSE(pipeline.Init(options, &error));
  options.curb_diagnostic = DiagnosticOptions();
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;
  ASSERT_TRUE(pipeline.Process(FlatCloud(), &result, &error)) << error;
  ASSERT_TRUE(result.curb_diagnostic.has_value());
  EXPECT_TRUE(result.curb_diagnostic->candidates.empty());
  EXPECT_FALSE(result.curb_diagnostic->positive_y.has_value());
  EXPECT_FALSE(result.curb_diagnostic->negative_y.has_value());
}

TEST(GeometryTraversabilityTest, RejectsInvalidInputWithoutReplacingResult) {
  PatchworkGroundSegmenter segmenter;
  std::string error;
  ASSERT_TRUE(segmenter.Init(PatchworkOptions{}, &error)) << error;
  GroundSegmentationResult result;
  result.ground_indices = {42};
  EXPECT_FALSE(segmenter.Segment(
      {{0.0F, 0.0F, std::numeric_limits<float>::quiet_NaN(), 1.0F}}, &result,
      &error));
  EXPECT_EQ(result.ground_indices, std::vector<uint32_t>{42});
  EXPECT_NE(error.find("non-finite"), std::string::npos);
}

TEST(GeometryTraversabilityTest, FailedReinitializationDisablesOldPipeline) {
  GeometryTraversabilityPipeline pipeline;
  std::string error;
  auto options = Options();
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;
  options.surface.coordinate_frame.clear();
  ASSERT_FALSE(pipeline.Init(options, &error));
  GeometryPipelineResult result;
  EXPECT_FALSE(pipeline.Process(FlatCloud(), &result, &error));
  EXPECT_NE(error.find("not initialized"), std::string::npos);
  ASSERT_TRUE(pipeline.Init(Options(), &error)) << error;
  EXPECT_TRUE(pipeline.Process(FlatCloud(), &result, &error)) << error;
}

TEST(GeometryTraversabilityTest, FailedReinitializationDisablesOldSegmenter) {
  PatchworkGroundSegmenter segmenter;
  std::string error;
  PatchworkOptions options;
  ASSERT_TRUE(segmenter.Init(options, &error)) << error;
  options.max_points = 0;
  ASSERT_FALSE(segmenter.Init(options, &error));
  GroundSegmentationResult result;
  EXPECT_FALSE(segmenter.Segment(FlatCloud(), &result, &error));
  EXPECT_NE(error.find("not initialized"), std::string::npos);
  ASSERT_TRUE(segmenter.Init(PatchworkOptions{}, &error)) << error;
  EXPECT_TRUE(segmenter.Segment(FlatCloud(), &result, &error)) << error;
}

TEST(GeometryTraversabilityTest, PreservesPointPartitionAndUnknownCoverage) {
  auto options = Options();
  GeometryTraversabilityPipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;
  const auto cloud = FlatCloud();
  GeometryPipelineResult result;
  ASSERT_TRUE(pipeline.Process(cloud, &result, &error)) << error;

  std::vector<uint8_t> seen(cloud.size(), 0);
  for (uint32_t index : result.ground.ground_indices) {
    ASSERT_LT(index, seen.size());
    EXPECT_EQ(seen[index], 0);
    seen[index] = 1;
  }
  for (uint32_t index : result.ground.nonground_indices) {
    ASSERT_LT(index, seen.size());
    EXPECT_EQ(seen[index], 0);
    seen[index] = 1;
  }
  EXPECT_TRUE(std::all_of(seen.begin(), seen.end(),
                          [](uint8_t value) { return value == 1; }));
  ASSERT_EQ(result.traversability.cells.size(), result.surface.cells.size());
  EXPECT_TRUE(std::all_of(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const lidar_fusion::terrain::TraversabilityCell& cell) {
        return !cell.risk_observed && !cell.risk_constrained_candidate;
      }));
}

TEST(GeometryTraversabilityTest, EmptyScanDoesNotInventSurfaceOrCoverage) {
  GeometryTraversabilityPipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.Init(Options(), &error)) << error;
  GeometryPipelineResult result;
  ASSERT_TRUE(pipeline.Process({}, &result, &error)) << error;
  EXPECT_TRUE(result.ground.ground_indices.empty());
  EXPECT_TRUE(result.ground.nonground_indices.empty());
  EXPECT_EQ(result.surface.status,
            lidar_fusion::terrain::TerrainEstimate::Status::kUnknownNoAnchor);
  EXPECT_TRUE(std::all_of(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const lidar_fusion::terrain::TraversabilityCell& cell) {
        return !cell.risk_observed && !cell.terrain_candidate &&
               !cell.risk_constrained_candidate;
      }));
}

TEST(GeometryTraversabilityTest, GravityAlignmentCorrectsTiltAndRejectsStale) {
  constexpr double angle = 0.2;
  const auto flat = FlatCloud();
  std::vector<PointXYZI> tilted = flat;
  for (auto& point : tilted) {
    const double x = point.x;
    const double z = point.z;
    point.x = static_cast<float>(std::cos(angle) * x - std::sin(angle) * z);
    point.z = static_cast<float>(std::sin(angle) * x + std::cos(angle) * z);
  }
  GravitySample gravity;
  gravity.up = {-std::sin(angle), 0.0, std::cos(angle)};
  gravity.timestamp_ns = 100;
  gravity.max_skew_ns = 10;

  GeometryTraversabilityPipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.Init(Options(), &error)) << error;
  GeometryPipelineResult result;
  const GravitySample unset_gravity;
  EXPECT_FALSE(pipeline.ProcessWithEvidence(tilted, 0, &unset_gravity, nullptr,
                                            &result, &error));
  ASSERT_TRUE(pipeline.ProcessWithEvidence(tilted, 105, &gravity, nullptr,
                                           &result, &error))
      << error;
  EXPECT_TRUE(result.gravity_aligned);
  EXPECT_NEAR(result.rotation_wxyz[0], std::cos(angle / 2.0), 1e-12);
  EXPECT_NEAR(result.rotation_wxyz[2], std::sin(angle / 2.0), 1e-12);
  ASSERT_EQ(result.ground.ground_indices.size() +
                result.ground.nonground_indices.size(),
            flat.size());
  ASSERT_GT(result.ground.ground_indices.size(), flat.size() * 9 / 10);
  for (const auto& cell : result.surface.cells) {
    if (cell.has_elevation) {
      EXPECT_NEAR(cell.elevation_z, -1.73, 1e-5);
    }
  }
  const auto previous = result.ground.ground_indices.size();
  EXPECT_FALSE(pipeline.ProcessWithEvidence(tilted, 111, &gravity, nullptr,
                                            &result, &error));
  EXPECT_EQ(result.ground.ground_indices.size(), previous);
  EXPECT_NE(error.find("stale"), std::string::npos);
  gravity.up = {0.0, 0.0, 0.0};
  EXPECT_FALSE(pipeline.ProcessWithEvidence(tilted, 100, &gravity, nullptr,
                                            &result, &error));
  gravity.up = {0.0, 0.0, -1.0};
  EXPECT_FALSE(pipeline.ProcessWithEvidence(tilted, 100, &gravity, nullptr,
                                            &result, &error));
}

TEST(GeometryTraversabilityTest, ExplicitCoverageIsMatchedAndObstacleVetoes) {
  auto options = Options();
  GeometryTraversabilityPipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;
  auto cloud = FlatCloud();
  cloud.push_back({4.2F, 0.2F, 0.5F, 1.0F});

  CoverageEvidence coverage;
  coverage.timestamp_ns = 100;
  coverage.coordinate_frame = options.surface.coordinate_frame;
  coverage.x_min = options.surface.x_min;
  coverage.y_min = options.surface.y_min;
  coverage.cell_size = options.surface.cell_size;
  coverage.nx = 40;
  coverage.ny = 40;
  coverage.observed.assign(coverage.nx * coverage.ny, 1);
  GeometryPipelineResult result;
  ASSERT_TRUE(pipeline.ProcessWithEvidence(cloud, 100, nullptr, &coverage,
                                           &result, &error))
      << error;
  EXPECT_GT(std::count_if(result.traversability.cells.begin(),
                          result.traversability.cells.end(),
                          [](const auto& cell) {
                            return cell.risk_constrained_candidate;
                          }),
            0);
  const auto cell_id = result.surface.CellId(24, 20);
  const auto& cell = result.traversability.cells[cell_id];
  EXPECT_TRUE(cell.risk_observed);
  EXPECT_NE(cell.risk_layers & lidar_fusion::terrain::kMeasuredRisk, 0U);
  EXPECT_EQ(cell.decision_state,
            lidar_fusion::terrain::DecisionState::kBlocked);
  EXPECT_FALSE(cell.risk_constrained_candidate);

  const auto candidate = std::find_if(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const auto& candidate_cell) {
        return candidate_cell.risk_constrained_candidate;
      });
  const std::size_t candidate_id =
      std::distance(result.traversability.cells.begin(), candidate);
  coverage.observed[candidate_id] = 0;
  ASSERT_TRUE(pipeline.ProcessWithEvidence(cloud, 100, nullptr, &coverage,
                                           &result, &error))
      << error;
  EXPECT_FALSE(result.traversability.cells[candidate_id].risk_observed);
  EXPECT_FALSE(
      result.traversability.cells[candidate_id].risk_constrained_candidate);

  coverage.timestamp_ns = 99;
  EXPECT_FALSE(pipeline.ProcessWithEvidence(cloud, 100, nullptr, &coverage,
                                            &result, &error));
  EXPECT_NE(error.find("coverage"), std::string::npos);
  coverage.timestamp_ns = 100;
  coverage.coordinate_frame = "wrong_frame";
  EXPECT_FALSE(pipeline.ProcessWithEvidence(cloud, 100, nullptr, &coverage,
                                            &result, &error));
  coverage.coordinate_frame = options.surface.coordinate_frame;
  coverage.observed[0] = 2;
  EXPECT_FALSE(pipeline.ProcessWithEvidence(cloud, 100, nullptr, &coverage,
                                            &result, &error));
}

TEST(PolarBoundaryTest, FindsNearestReturnAndKeepsMissingRaysUnknown) {
  const std::vector<PointXYZI> cloud = {{5.0F, 0.0F, -1.0F, 1.0F},
                                        {3.0F, 0.0F, -1.0F, 1.0F},
                                        {40.0F, 0.0F, 0.0F, 1.0F},
                                        {-4.0F, 0.0F, 0.0F, 1.0F}};
  PolarBoundary rays;
  std::string error;
  ASSERT_TRUE(
      ExtractPolarBoundary(cloud, {0, 1, 2, 3}, 2.7F, 40.0F, &rays, &error))
      << error;
  EXPECT_TRUE(rays[180].observed);
  EXPECT_FLOAT_EQ(rays[180].distance, 3.0F);
  EXPECT_EQ(rays[180].point_index, 1);
  EXPECT_TRUE(rays[0].observed);
  EXPECT_EQ(rays[0].point_index, 3);
  EXPECT_FALSE(rays[1].observed);
  EXPECT_EQ(std::count_if(rays.begin(), rays.end(),
                          [](const PolarHit& hit) { return hit.observed; }),
            2);
}

TEST(PolarBoundaryTest, RejectsInvalidInputsWithoutReplacingOutput) {
  PolarBoundary rays{};
  rays[0].observed = true;
  std::string error;
  EXPECT_FALSE(ExtractPolarBoundary({}, {1}, 2.7F, 40.0F, &rays, &error));
  EXPECT_TRUE(rays[0].observed);
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(ExtractPolarBoundary({}, {}, 40.0F, 2.7F, &rays, &error));
}

TEST(VisibilityProxyTest, OneRayCanMarkAllBandsWithoutProvingCoverage) {
  lidar_fusion::terrain::TerrainEstimate surface;
  surface.config = Options().surface;
  surface.nx = 40;
  surface.ny = 40;
  surface.cells.resize(surface.nx * surface.ny);
  const auto id = surface.CellId(22, 20);
  auto& cell = surface.cells[id];
  cell.status = lidar_fusion::terrain::CellStatus::kSupported;
  cell.has_elevation = true;
  cell.elevation_z = -1.73;
  VisibilityCoverageOptions options;
  options.band_min_z = 0.45;
  options.band_max_z = 0.8;
  std::vector<uint8_t> proxy;
  std::string error;
  ASSERT_TRUE(BuildSingleOriginVisibilityCoverage(
      {{4.5F, 0.2F, -2.0F, 1.0F}}, surface,
      std::vector<uint8_t>(surface.cells.size(), 0), options, &proxy, &error))
      << error;
  EXPECT_EQ(proxy[id], 1);
}

TEST(DecoupledGroundRiskTest,
     GatesIsolatedFlatRoofAndPreservesAllPointObstacleRisk) {
  auto options = Options();
  options.gate_ground_with_surface = true;
  options.all_point_obstacle_risk = true;
  options.min_obstacle_height_m = 0.15;
  options.max_obstacle_height_m = 2.5;
  options.visibility_coverage = VisibilityCoverageOptions{};

  GeometryTraversabilityPipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.Init(options, &error)) << error;

  auto cloud = FlatCloud();
  // Isolated flat raised surface (simulating a car roof around x=10, y=0,
  // z=-0.3) that Patchwork++ may classify as flat ground.
  const std::size_t roof_start = cloud.size();
  for (float dx : {0.0F, 0.15F, 0.30F}) {
    for (float dy : {-0.2F, 0.0F, 0.2F, 0.4F}) {
      cloud.push_back({10.0F + dx, dy, -0.30F, 1.0F});
    }
  }
  const std::size_t roof_end = cloud.size();
  // Overhead high canopy > 2.5 m above clear road at (4.5, 0.0) should not
  // mark obstacle risk on the road cell below.
  cloud.push_back({4.5F, 0.0F, 1.50F, 1.0F});
  // Mid-height pole/tree trunk on clear road cell (6.5, 0.0) MUST mark risk.
  cloud.push_back({6.5F, 0.0F, -0.80F, 1.0F});

  GeometryPipelineResult result;
  ASSERT_TRUE(pipeline.Process(cloud, &result, &error)) << error;
  EXPECT_TRUE(result.ray_band_proxy_applied);
  ASSERT_EQ(result.ray_band_proxy.size(), result.surface.cells.size());
  EXPECT_TRUE(std::all_of(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const auto& cell) {
        return !cell.risk_observed && !cell.risk_constrained_candidate;
      }));

  std::vector<uint8_t> is_ground(cloud.size(), 0);
  for (uint32_t idx : result.ground.ground_indices) {
    is_ground[idx] = 1;
  }
  for (std::size_t idx = roof_start; idx < roof_end; ++idx) {
    EXPECT_EQ(is_ground[idx], 0U)
        << "isolated elevated flat roof must not remain confirmed ground";
  }

  const std::size_t roof_cell = result.surface.CellId(30, 20);
  EXPECT_NE(result.traversability.cells[roof_cell].risk_layers &
                lidar_fusion::terrain::kMeasuredRisk,
            0U);
  EXPECT_FALSE(
      result.traversability.cells[roof_cell].risk_constrained_candidate);

  const std::size_t trunk_cell = result.surface.CellId(26, 20);
  EXPECT_NE(result.traversability.cells[trunk_cell].risk_layers &
                lidar_fusion::terrain::kMeasuredRisk,
            0U);
  // Cell behind trunk along +x ray (e.g., (8.5, 0) -> cell 28, 20) must not
  // receive unverified observed coverage if occluded by trunk.
  const std::size_t occluded_cell = result.surface.CellId(28, 20);
  EXPECT_EQ(result.ray_band_proxy[occluded_cell], 0);

  const std::size_t canopy_road_cell = result.surface.CellId(24, 20);
  EXPECT_EQ(result.traversability.cells[canopy_road_cell].risk_layers &
                lidar_fusion::terrain::kMeasuredRisk,
            0U);
}

TEST(RadialCurbPolylineTest,
     ExtractsCurvedCurbWithSetbackWallAndRejectsColocatedWall) {
  auto config = Options().surface;
  lidar_fusion::terrain::TerrainEstimate surface;
  surface.config = config;
  surface.nx = 40;
  surface.ny = 40;
  surface.cells.resize(surface.nx * surface.ny);

  std::vector<PointXYZI> cloud;
  std::vector<uint32_t> nonground;
  // Build inner supported road cells around a curved arc at radius ~6.0 m
  // in front (+x) across angles [-0.45, 0.45] rad, plus curb at r=6.2 m
  // and setback building/trees behind the curb at r=7.0 m.
  for (int i = -18; i <= 18; ++i) {
    const float theta = static_cast<float>(i) * 0.025F;
    for (float r : {4.2F, 4.7F, 5.2F, 5.7F}) {
      const float x = r * std::cos(theta);
      const float y = r * std::sin(theta);
      const auto ix =
          static_cast<std::size_t>((x - config.x_min) / config.cell_size);
      const auto iy =
          static_cast<std::size_t>((y - config.y_min) / config.cell_size);
      auto& cell = surface.cells[surface.CellId(ix, iy)];
      cell.status = lidar_fusion::terrain::CellStatus::kSupported;
      cell.has_elevation = true;
      cell.elevation_z = 0.0;
      cloud.push_back({x, y, 0.0F, 1.0F});
    }
    if (i <= 8) {
      // Genuine 0.14 m curb at r=6.2 m with setback tall obstacle at r=7.0 m.
      for (float z : {0.10F, 0.16F}) {
        nonground.push_back(cloud.size());
        cloud.push_back(
            {6.2F * std::cos(theta), 6.2F * std::sin(theta), z, 1.0F});
      }
      nonground.push_back(cloud.size());
      cloud.push_back(
          {7.0F * std::cos(theta), 7.0F * std::sin(theta), 1.2F, 1.0F});
    } else {
      // Co-located tall wall directly at r=6.2 m (must NOT emit curb).
      nonground.push_back(cloud.size());
      cloud.push_back(
          {6.2F * std::cos(theta), 6.2F * std::sin(theta), 0.14F, 1.0F});
      nonground.push_back(cloud.size());
      cloud.push_back(
          {6.25F * std::cos(theta), 6.25F * std::sin(theta), 0.90F, 1.0F});
    }
  }

  auto curb_opts = DiagnosticOptions();
  curb_opts.mode = CurbExtractionMode::kRadialStepPolyline;
  curb_opts.min_face_points = 2;
  curb_opts.max_line_gap_m = 1.0;
  curb_opts.min_line_length_m = 1.5;

  CurbDiagnostic result;
  std::string error;
  ASSERT_TRUE(ExtractCurbDiagnostic(cloud, nonground, surface, curb_opts,
                                    &result, &error))
      << error;
  EXPECT_GE(result.candidates.size(), 15U);
  EXPECT_FALSE(result.polylines.empty());
  for (const auto& candidate : result.candidates) {
    const double angle = std::atan2(candidate.y, candidate.x);
    EXPECT_LT(angle, 0.22) << "co-located wall sector should not emit curb";
  }
}

}  // namespace
}  // namespace lidar_traversability
}  // namespace apollo
