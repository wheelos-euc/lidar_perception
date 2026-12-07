// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"

#include "modules/lidar_traversability/component/diagnostic_adapter.h"
#include "modules/lidar_traversability/core/geometry_traversability.h"
#include "modules/lidar_traversability/core/polar_boundary.h"
#include "modules/lidar_traversability/core/visibility_coverage.h"

namespace {

using apollo::lidar_traversability::CalibratedGravityDirection;
using apollo::lidar_traversability::CurbDiagnosticOptions;
using apollo::lidar_traversability::CurbExtractionMode;
using apollo::lidar_traversability::CurbLine;
using apollo::lidar_traversability::DiagnosticAdapter;
using apollo::lidar_traversability::DiagnosticCurbLine;
using apollo::lidar_traversability::ExtractPolarBoundary;
using apollo::lidar_traversability::GeometryPipelineOptions;
using apollo::lidar_traversability::GeometryPipelineResult;
using apollo::lidar_traversability::GeometryTraversabilityPipeline;
using apollo::lidar_traversability::PointXYZI;
using apollo::lidar_traversability::PolarBoundary;
using apollo::lidar_traversability::TraversabilityDiagnosticConfig;
using apollo::lidar_traversability::TraversabilityDiagnosticFrame;
using apollo::lidar_traversability::VisibilityCoverageOptions;
using Json = nlohmann::json;

constexpr std::array<double, 6> kRangeEdges{0.0, 5.0, 10.0, 20.0, 30.0, 50.0};
constexpr uint32_t kMaxPoints = 300000;
constexpr float kCompareMin = 2.7F;
constexpr float kCompareMax = 40.0F;
constexpr double kDatasetIntensityScale = 0.0001;

struct BinaryCounts {
  uint64_t true_positive = 0;
  uint64_t false_positive = 0;
  uint64_t false_negative = 0;
  uint64_t true_negative = 0;

  void Add(bool prediction, bool truth) {
    if (prediction && truth) {
      ++true_positive;
    } else if (prediction) {
      ++false_positive;
    } else if (truth) {
      ++false_negative;
    } else {
      ++true_negative;
    }
  }

  BinaryCounts& operator+=(const BinaryCounts& rhs) {
    true_positive += rhs.true_positive;
    false_positive += rhs.false_positive;
    false_negative += rhs.false_negative;
    true_negative += rhs.true_negative;
    return *this;
  }
};

struct SyntheticTiltEvaluation {
  uint64_t frames = 0;
  uint64_t points = 0;
  uint64_t unaligned_partition_changes = 0;
  uint64_t aligned_partition_changes = 0;
  uint64_t unaligned_changed_frames = 0;
  uint64_t aligned_changed_frames = 0;
  BinaryCounts unaligned_road_ground;
  BinaryCounts aligned_road_ground;
  BinaryCounts unaligned_ground_including_terrain;
  BinaryCounts aligned_ground_including_terrain;
  double round_trip_error_sum_m = 0.0;
  double round_trip_error_max_m = 0.0;
  std::vector<double> unaligned_pipeline_ms;
  std::vector<double> aligned_adapter_ms;
  Json frame_samples = Json::array();
};

struct ObstacleInstanceSafety {
  uint64_t total_instances = 0;
  uint64_t instances_any_ground_fp = 0;
  uint64_t instances_majority_ground_fp = 0;
  uint64_t instances_missing_from_risk_grid = 0;
  uint64_t instance_points = 0;
  uint64_t instance_ground_fp_points = 0;

  ObstacleInstanceSafety& operator+=(const ObstacleInstanceSafety& rhs) {
    total_instances += rhs.total_instances;
    instances_any_ground_fp += rhs.instances_any_ground_fp;
    instances_majority_ground_fp += rhs.instances_majority_ground_fp;
    instances_missing_from_risk_grid += rhs.instances_missing_from_risk_grid;
    instance_points += rhs.instance_points;
    instance_ground_fp_points += rhs.instance_ground_fp_points;
    return *this;
  }
};

struct Evaluation {
  uint64_t frames = 0;
  uint64_t points = 0;
  uint64_t ignored_points = 0;
  uint64_t demoted_ground_points = 0;
  uint64_t geometry_candidate_cells = 0;
  uint64_t risk_observed_cells = 0;
  uint64_t risk_constrained_candidate_cells = 0;
  uint64_t ray_band_proxy_cells = 0;
  uint64_t geometry_blocked_cells = 0;
  uint64_t observed_root_connected_frames = 0;
  uint64_t observed_root_vetoed_frames = 0;
  uint64_t unknown_root_frames = 0;
  uint64_t curb_candidate_cells = 0;
  uint64_t curb_polylines = 0;
  uint64_t frames_with_curb_candidates = 0;
  uint64_t frames_with_curb_polylines = 0;
  uint64_t frames_with_positive_y_line = 0;
  uint64_t frames_with_negative_y_line = 0;
  uint64_t curb_candidates_near_road_boundary_proxy = 0;
  double curb_polyline_total_length_m = 0.0;
  uint64_t curb_ignored_points = 0;
  std::map<uint16_t, uint64_t> curb_points_by_raw_label;
  std::vector<double> curb_ms;
  std::vector<double> runtime_adapter_ms;
  std::optional<SyntheticTiltEvaluation> synthetic_tilt;
  ObstacleInstanceSafety obstacle_instances_all;
  ObstacleInstanceSafety obstacle_instances_car;
  BinaryCounts ground;
  BinaryCounts ground_including_terrain;
  BinaryCounts ground_in_range;
  BinaryCounts ground_including_terrain_in_range;
  std::array<BinaryCounts, 6> by_range;
  std::array<BinaryCounts, 6> ground_including_terrain_by_range;
  std::map<uint16_t, std::array<uint64_t, 2>> ground_by_raw_label;
  std::map<uint16_t, uint64_t> ignored_by_raw_label;
  std::vector<double> patchwork_ms;
  std::vector<double> pipeline_ms;
  std::vector<double> algorithm_ms;
  std::vector<double> ground_adapter_ms;
  std::vector<double> surface_input_ms;
  std::vector<double> surface_estimation_ms;
  std::vector<double> risk_grid_ms;
  std::vector<double> ray_band_proxy_ms;
  std::vector<double> classification_ms;
  std::vector<double> polar_ms;
  std::vector<double> grid_projection_ms;
  std::vector<double> grid_after_ground_ms;
  std::vector<double> grid_with_projection_ms;
  std::vector<double> polar_with_ground_ms;
  std::vector<double> polar_error_m;
  std::vector<double> grid_error_m;
  Json frame_samples = Json::array();
  uint64_t oracle_rays = 0;
  uint64_t polar_hits_on_oracle = 0;
  uint64_t grid_hits_on_oracle = 0;
  uint64_t polar_within_half_m = 0;
  uint64_t grid_within_half_m = 0;
  uint64_t polar_farther_half_m = 0;
  uint64_t grid_farther_half_m = 0;
  uint64_t polar_hits = 0;
  uint64_t grid_hits = 0;
};

struct Frame {
  std::string sequence;
  std::string frame_id;
  std::vector<PointXYZI> cloud;
  std::vector<uint32_t> labels;
};

bool IsKnownSemanticKitty(uint16_t label) {
  switch (label) {
    case 0:
    case 1:
    case 10:
    case 11:
    case 13:
    case 15:
    case 16:
    case 18:
    case 20:
    case 30:
    case 31:
    case 32:
    case 40:
    case 44:
    case 48:
    case 49:
    case 50:
    case 51:
    case 52:
    case 60:
    case 70:
    case 71:
    case 72:
    case 80:
    case 81:
    case 99:
    case 252:
    case 253:
    case 254:
    case 255:
    case 256:
    case 257:
    case 258:
    case 259:
      return true;
    default:
      return false;
  }
}

bool IsGround(const std::string& dataset, uint16_t label) {
  if (dataset == "semantic_kitti") {
    return label == 40 || label == 44 || label == 48 || label == 49 ||
           label == 60;
  }
  return label == 22;
}

bool IsValidLabel(const std::string& dataset, uint16_t label) {
  if (dataset == "semantic_kitti") {
    return IsKnownSemanticKitty(label) && label != 0 && label != 1 &&
           label != 52 && label != 99;
  }
  if (dataset == "semantic_poss") {
    return label == 4 || label == 5 || label == 6 || label == 7 || label == 8 ||
           label == 9 || label == 10 || label == 11 || label == 12 ||
           label == 13 || label == 14 || label == 15 || label == 16 ||
           label == 17 || label == 21 || label == 22;
  }
  throw std::runtime_error("unsupported dataset name: " + dataset);
}

bool ReadExact(std::istream* input, char* destination, std::size_t size) {
  input->read(destination, static_cast<std::streamsize>(size));
  return input->gcount() == static_cast<std::streamsize>(size);
}

bool ReadFrame(std::istream* input, Frame* frame, bool* end_seen) {
  std::string header;
  while (std::getline(*input, header)) {
    if (!header.empty()) {
      break;
    }
  }
  if (!input->good() && header.empty()) {
    return false;
  }
  if (header == "END") {
    *end_seen = true;
    return false;
  }

  std::istringstream parser(header);
  std::string marker;
  uint32_t point_count = 0;
  std::string extra;
  if (!(parser >> marker >> frame->sequence >> frame->frame_id >>
        point_count) ||
      marker != "FRAME" || (parser >> extra) || point_count > kMaxPoints) {
    throw std::runtime_error("invalid frame header: " + header);
  }
  frame->cloud.resize(point_count);
  frame->labels.resize(point_count);
  const std::size_t cloud_bytes = point_count * sizeof(PointXYZI);
  const std::size_t label_bytes = point_count * sizeof(uint32_t);
  if (!ReadExact(input, reinterpret_cast<char*>(frame->cloud.data()),
                 cloud_bytes) ||
      !ReadExact(input, reinterpret_cast<char*>(frame->labels.data()),
                 label_bytes)) {
    throw std::runtime_error("truncated binary frame payload");
  }
  char terminator = '\0';
  if (!input->get(terminator) || terminator != '\n') {
    throw std::runtime_error("missing frame payload terminator");
  }
  return true;
}

double Quantile(std::vector<double> samples, double quantile) {
  if (samples.empty()) {
    return 0.0;
  }
  const std::size_t index = static_cast<std::size_t>(
      std::floor(quantile * static_cast<double>(samples.size() - 1)));
  std::nth_element(samples.begin(), samples.begin() + index, samples.end());
  return samples[index];
}

Json CountsJson(const BinaryCounts& counts) {
  const double precision_denominator =
      static_cast<double>(counts.true_positive + counts.false_positive);
  const double recall_denominator =
      static_cast<double>(counts.true_positive + counts.false_negative);
  const double union_count = static_cast<double>(
      counts.true_positive + counts.false_positive + counts.false_negative);
  const double precision =
      precision_denominator == 0.0
          ? 0.0
          : static_cast<double>(counts.true_positive) / precision_denominator;
  const double recall =
      recall_denominator == 0.0
          ? 0.0
          : static_cast<double>(counts.true_positive) / recall_denominator;
  return Json{
      {"tp", counts.true_positive},
      {"fp", counts.false_positive},
      {"fn", counts.false_negative},
      {"tn", counts.true_negative},
      {"precision", precision},
      {"recall", recall},
      {"f1", precision + recall == 0.0
                 ? 0.0
                 : 2.0 * precision * recall / (precision + recall)},
      {"iou", union_count == 0.0
                  ? 0.0
                  : static_cast<double>(counts.true_positive) / union_count}};
}

Json Distribution(const std::vector<double>& values) {
  if (values.empty()) {
    return {{"count", 0},     {"mean", nullptr}, {"p50", nullptr},
            {"p95", nullptr}, {"p99", nullptr},  {"max", nullptr}};
  }
  return {{"count", values.size()},
          {"mean",
           std::accumulate(values.begin(), values.end(), 0.0) / values.size()},
          {"p50", Quantile(values, 0.50)},
          {"p95", Quantile(values, 0.95)},
          {"p99", Quantile(values, 0.99)},
          {"max", *std::max_element(values.begin(), values.end())}};
}

Json SyntheticTiltJson(const SyntheticTiltEvaluation& evaluation) {
  return {
      {"frames", evaluation.frames},
      {"points", evaluation.points},
      {"unaligned_partition_changes", evaluation.unaligned_partition_changes},
      {"aligned_partition_changes", evaluation.aligned_partition_changes},
      {"unaligned_changed_frames", evaluation.unaligned_changed_frames},
      {"aligned_changed_frames", evaluation.aligned_changed_frames},
      {"unaligned_road_ground", CountsJson(evaluation.unaligned_road_ground)},
      {"aligned_road_ground", CountsJson(evaluation.aligned_road_ground)},
      {"unaligned_ground_including_terrain",
       CountsJson(evaluation.unaligned_ground_including_terrain)},
      {"aligned_ground_including_terrain",
       CountsJson(evaluation.aligned_ground_including_terrain)},
      {"round_trip_mean_error_m",
       evaluation.points == 0 ? 0.0
                              : evaluation.round_trip_error_sum_m /
                                    static_cast<double>(evaluation.points)},
      {"round_trip_max_error_m", evaluation.round_trip_error_max_m},
      {"unaligned_pipeline_ms", Distribution(evaluation.unaligned_pipeline_ms)},
      {"aligned_adapter_ms", Distribution(evaluation.aligned_adapter_ms)},
      {"frame_samples", evaluation.frame_samples},
  };
}

void UpdateComparison(const Frame& frame, const std::string& dataset,
                      const GeometryPipelineResult& result,
                      Evaluation* evaluation) {
  using apollo::lidar_fusion::terrain::kMeasuredRisk;
  PolarBoundary polar;
  std::string error;
  const auto polar_start = std::chrono::steady_clock::now();
  if (!ExtractPolarBoundary(frame.cloud, result.ground.nonground_indices,
                            kCompareMin, kCompareMax, &polar, &error)) {
    throw std::runtime_error("polar extraction failed: " + error);
  }
  const auto polar_end = std::chrono::steady_clock::now();

  const auto projection_start = std::chrono::steady_clock::now();
  std::vector<PointXYZI> centers;
  std::vector<uint32_t> center_indices;
  const auto& surface = result.surface;
  for (std::size_t x = 0; x < surface.nx; ++x) {
    for (std::size_t y = 0; y < surface.ny; ++y) {
      const auto id = surface.CellId(x, y);
      if ((result.traversability.cells[id].risk_layers & kMeasuredRisk) == 0) {
        continue;
      }
      centers.push_back(
          {static_cast<float>(surface.config.x_min +
                              (x + 0.5) * surface.config.cell_size),
           static_cast<float>(surface.config.y_min +
                              (y + 0.5) * surface.config.cell_size),
           0.0F, 0.0F});
      center_indices.push_back(static_cast<uint32_t>(centers.size() - 1));
    }
  }
  PolarBoundary grid;
  if (!ExtractPolarBoundary(centers, center_indices, kCompareMin, kCompareMax,
                            &grid, &error)) {
    throw std::runtime_error("grid projection failed: " + error);
  }
  const auto projection_end = std::chrono::steady_clock::now();

  std::vector<uint32_t> oracle_indices;
  oracle_indices.reserve(frame.cloud.size());
  for (std::size_t i = 0; i < frame.labels.size(); ++i) {
    const uint16_t label = static_cast<uint16_t>(frame.labels[i] & 0xFFFFU);
    if (!IsValidLabel(dataset, label)) {
      continue;
    }
    // KITTI terrain is excluded from this non-ground semantic proxy.
    if (!IsGround(dataset, label) &&
        !(dataset == "semantic_kitti" && label == 72)) {
      oracle_indices.push_back(static_cast<uint32_t>(i));
    }
  }
  PolarBoundary oracle;
  if (!ExtractPolarBoundary(frame.cloud, oracle_indices, kCompareMin,
                            kCompareMax, &oracle, &error)) {
    throw std::runtime_error("semantic oracle projection failed: " + error);
  }

  evaluation->algorithm_ms.push_back(result.elapsed_ms);
  evaluation->ground_adapter_ms.push_back(result.ground_adapter_elapsed_ms);
  evaluation->polar_ms.push_back(
      std::chrono::duration<double, std::milli>(polar_end - polar_start)
          .count());
  evaluation->grid_projection_ms.push_back(
      std::chrono::duration<double, std::milli>(projection_end -
                                                projection_start)
          .count());
  const double polar_ms = evaluation->polar_ms.back();
  const double projection_ms = evaluation->grid_projection_ms.back();
  evaluation->grid_after_ground_ms.push_back(result.elapsed_ms -
                                             result.ground_adapter_elapsed_ms);
  evaluation->grid_with_projection_ms.push_back(result.elapsed_ms +
                                                projection_ms);
  evaluation->polar_with_ground_ms.push_back(result.ground_adapter_elapsed_ms +
                                             polar_ms);
  evaluation->frame_samples.push_back(
      {{"sequence", frame.sequence},
       {"frame", frame.frame_id},
       {"points", frame.cloud.size()},
       {"grid_algorithm_ms", result.elapsed_ms},
       {"ground_adapter_ms", result.ground_adapter_elapsed_ms},
       {"surface_input_ms", result.surface_input_elapsed_ms},
       {"surface_estimation_ms", result.surface_estimation_elapsed_ms},
       {"risk_grid_ms", result.risk_grid_elapsed_ms},
       {"classification_ms", result.classification_elapsed_ms},
       {"polar_ms", polar_ms},
       {"grid_projection_ms", projection_ms}});
  for (std::size_t i = 0; i < polar.size(); ++i) {
    evaluation->polar_hits += polar[i].observed;
    evaluation->grid_hits += grid[i].observed;
    if (!oracle[i].observed) {
      continue;
    }
    ++evaluation->oracle_rays;
    if (polar[i].observed) {
      ++evaluation->polar_hits_on_oracle;
      const double error_m = std::abs(polar[i].distance - oracle[i].distance);
      evaluation->polar_error_m.push_back(error_m);
      evaluation->polar_within_half_m += error_m <= 0.5;
      evaluation->polar_farther_half_m +=
          polar[i].distance - oracle[i].distance > 0.5;
    }
    if (grid[i].observed) {
      ++evaluation->grid_hits_on_oracle;
      const double error_m = std::abs(grid[i].distance - oracle[i].distance);
      evaluation->grid_error_m.push_back(error_m);
      evaluation->grid_within_half_m += error_m <= 0.5;
      evaluation->grid_farther_half_m +=
          grid[i].distance - oracle[i].distance > 0.5;
    }
  }
  auto& sample = evaluation->frame_samples.back();
  sample["oracle_rays"] = evaluation->oracle_rays;
  sample["polar_hits_on_oracle"] = evaluation->polar_hits_on_oracle;
  sample["grid_hits_on_oracle"] = evaluation->grid_hits_on_oracle;
  sample["polar_within_0_5m"] = evaluation->polar_within_half_m;
  sample["grid_within_0_5m"] = evaluation->grid_within_half_m;
  sample["polar_farther_0_5m"] = evaluation->polar_farther_half_m;
  sample["grid_farther_0_5m"] = evaluation->grid_farther_half_m;
  if (result.curb_diagnostic.has_value()) {
    sample["curb_candidate_cells"] = result.curb_diagnostic->candidates.size();
    sample["curb_positive_y_line"] =
        result.curb_diagnostic->positive_y.has_value();
    sample["curb_negative_y_line"] =
        result.curb_diagnostic->negative_y.has_value();
    sample["curb_diagnostic_ms"] = result.curb_diagnostic_elapsed_ms;
  }
}

void MergeComparison(const Evaluation& from, Evaluation* to) {
  const auto append = [](const std::vector<double>& src,
                         std::vector<double>* dst) {
    dst->insert(dst->end(), src.begin(), src.end());
  };
  append(from.algorithm_ms, &to->algorithm_ms);
  append(from.ground_adapter_ms, &to->ground_adapter_ms);
  append(from.polar_ms, &to->polar_ms);
  append(from.grid_projection_ms, &to->grid_projection_ms);
  append(from.grid_after_ground_ms, &to->grid_after_ground_ms);
  append(from.grid_with_projection_ms, &to->grid_with_projection_ms);
  append(from.polar_with_ground_ms, &to->polar_with_ground_ms);
  append(from.polar_error_m, &to->polar_error_m);
  append(from.grid_error_m, &to->grid_error_m);
  for (const auto& frame : from.frame_samples) {
    to->frame_samples.push_back(frame);
  }
  to->oracle_rays += from.oracle_rays;
  to->polar_hits += from.polar_hits;
  to->grid_hits += from.grid_hits;
  to->polar_hits_on_oracle += from.polar_hits_on_oracle;
  to->grid_hits_on_oracle += from.grid_hits_on_oracle;
  to->polar_within_half_m += from.polar_within_half_m;
  to->grid_within_half_m += from.grid_within_half_m;
  to->polar_farther_half_m += from.polar_farther_half_m;
  to->grid_farther_half_m += from.grid_farther_half_m;
}

Json InstanceSafetyJson(const ObstacleInstanceSafety& stats) {
  const double total = static_cast<double>(stats.total_instances);
  const double pts = static_cast<double>(stats.instance_points);
  return {
      {"total_instances", stats.total_instances},
      {"instances_any_ground_fp", stats.instances_any_ground_fp},
      {"instances_majority_ground_fp", stats.instances_majority_ground_fp},
      {"instances_missing_from_risk_grid",
       stats.instances_missing_from_risk_grid},
      {"missing_from_risk_rate",
       total == 0.0
           ? 0.0
           : static_cast<double>(stats.instances_missing_from_risk_grid) /
                 total},
      {"instance_points", stats.instance_points},
      {"instance_ground_fp_points", stats.instance_ground_fp_points},
      {"point_ground_fp_rate",
       pts == 0.0 ? 0.0
                  : static_cast<double>(stats.instance_ground_fp_points) / pts},
  };
}

Json EvaluationJson(const Evaluation& evaluation) {
  Json ranges = Json::array();
  Json terrain_ranges = Json::array();
  for (std::size_t i = 0; i < evaluation.by_range.size(); ++i) {
    const double min_range = kRangeEdges[i];
    const double max_range = i + 1 < kRangeEdges.size()
                                 ? kRangeEdges[i + 1]
                                 : std::numeric_limits<double>::infinity();
    ranges.push_back({{"range_m",
                       {min_range, std::isfinite(max_range) ? Json(max_range)
                                                            : Json(nullptr)}},
                      {"ground", CountsJson(evaluation.by_range[i])}});
    terrain_ranges.push_back(
        {{"range_m",
          {min_range,
           std::isfinite(max_range) ? Json(max_range) : Json(nullptr)}},
         {"ground",
          CountsJson(evaluation.ground_including_terrain_by_range[i])}});
  }
  Json raw_labels = Json::object();
  Json ignored_labels = Json::object();
  Json curb_raw_labels = Json::object();
  for (const auto& entry : evaluation.ground_by_raw_label) {
    raw_labels[std::to_string(entry.first)] = {
        {"points", entry.second[0]}, {"predicted_ground", entry.second[1]}};
  }
  for (const auto& entry : evaluation.curb_points_by_raw_label) {
    curb_raw_labels[std::to_string(entry.first)] = entry.second;
  }
  for (const auto& entry : evaluation.ignored_by_raw_label) {
    ignored_labels[std::to_string(entry.first)] = entry.second;
  }
  const double mean_patchwork =
      evaluation.patchwork_ms.empty()
          ? 0.0
          : std::accumulate(evaluation.patchwork_ms.begin(),
                            evaluation.patchwork_ms.end(), 0.0) /
                evaluation.patchwork_ms.size();
  const double mean_pipeline =
      evaluation.pipeline_ms.empty()
          ? 0.0
          : std::accumulate(evaluation.pipeline_ms.begin(),
                            evaluation.pipeline_ms.end(), 0.0) /
                evaluation.pipeline_ms.size();
  return Json{
      {"frames", evaluation.frames},
      {"points", evaluation.points},
      {"ignored_or_unlabeled_points", evaluation.ignored_points},
      {"ignored_raw_labels", std::move(ignored_labels)},
      {"demoted_ground_points", evaluation.demoted_ground_points},
      {"obstacle_instance_safety",
       {{"all_foreground",
         InstanceSafetyJson(evaluation.obstacle_instances_all)},
        {"car", InstanceSafetyJson(evaluation.obstacle_instances_car)}}},
      {"ground_segmentation", CountsJson(evaluation.ground)},
      {"ground_segmentation_in_algorithm_range",
       CountsJson(evaluation.ground_in_range)},
      {"ground_including_terrain_in_algorithm_range",
       CountsJson(evaluation.ground_including_terrain_in_range)},
      {"pipeline_stage_ms",
       {{"ground_adapter", Distribution(evaluation.ground_adapter_ms)},
        {"surface_input", Distribution(evaluation.surface_input_ms)},
        {"surface_estimation", Distribution(evaluation.surface_estimation_ms)},
        {"risk_grid", Distribution(evaluation.risk_grid_ms)},
        {"ray_band_proxy", Distribution(evaluation.ray_band_proxy_ms)},
        {"classification", Distribution(evaluation.classification_ms)}}},
      {"synthetic_gravity_tilt",
       evaluation.synthetic_tilt.has_value()
           ? SyntheticTiltJson(*evaluation.synthetic_tilt)
           : Json(nullptr)},
      {"ground_segmentation_by_range", std::move(ranges)},
      {"ground_including_terrain",
       CountsJson(evaluation.ground_including_terrain)},
      {"ground_including_terrain_by_range", std::move(terrain_ranges)},
      {"ground_prediction_by_raw_label", std::move(raw_labels)},
      {"curb_diagnostic",
       {{"candidate_cells", evaluation.curb_candidate_cells},
        {"polylines", evaluation.curb_polylines},
        {"polyline_total_length_m", evaluation.curb_polyline_total_length_m},
        {"frames_with_candidates", evaluation.frames_with_curb_candidates},
        {"frames_with_polylines", evaluation.frames_with_curb_polylines},
        {"frames_with_positive_y_line", evaluation.frames_with_positive_y_line},
        {"frames_with_negative_y_line", evaluation.frames_with_negative_y_line},
        {"candidates_near_road_boundary_proxy",
         evaluation.curb_candidates_near_road_boundary_proxy},
        {"ignored_or_unlisted_candidate_points",
         evaluation.curb_ignored_points},
        {"candidate_points_by_raw_label", std::move(curb_raw_labels)},
        {"elapsed_ms", Distribution(evaluation.curb_ms)}}},
      {"runtime_diagnostic_adapter_ms",
       Distribution(evaluation.runtime_adapter_ms)},
      {"geometry_candidate_cells", evaluation.geometry_candidate_cells},
      {"risk_observed_cells", evaluation.risk_observed_cells},
      {"risk_constrained_candidate_cells",
       evaluation.risk_constrained_candidate_cells},
      {"ray_band_proxy_cells", evaluation.ray_band_proxy_cells},
      {"geometry_blocked_cells", evaluation.geometry_blocked_cells},
      {"root_status_frames",
       {{"observed_root_connected", evaluation.observed_root_connected_frames},
        {"observed_root_vetoed", evaluation.observed_root_vetoed_frames},
        {"unknown_no_root", evaluation.unknown_root_frames}}},
      {"comparison",
       {{"oracle_rays", evaluation.oracle_rays},
        {"polar_hit_rays", evaluation.polar_hits},
        {"grid_hit_rays", evaluation.grid_hits},
        {"polar_hits_on_oracle", evaluation.polar_hits_on_oracle},
        {"grid_hits_on_oracle", evaluation.grid_hits_on_oracle},
        {"polar_within_0_5m", evaluation.polar_within_half_m},
        {"grid_within_0_5m", evaluation.grid_within_half_m},
        {"polar_farther_0_5m", evaluation.polar_farther_half_m},
        {"grid_farther_0_5m", evaluation.grid_farther_half_m},
        {"polar_matched_absolute_error_m",
         Distribution(evaluation.polar_error_m)},
        {"grid_matched_absolute_error_m",
         Distribution(evaluation.grid_error_m)},
        {"algorithm_grid_ms", Distribution(evaluation.algorithm_ms)},
        {"shared_ground_adapter_ms",
         Distribution(evaluation.ground_adapter_ms)},
        {"polar_extractor_ms", Distribution(evaluation.polar_ms)},
        {"grid_boundary_projection_ms",
         Distribution(evaluation.grid_projection_ms)},
        {"grid_after_ground_ms", Distribution(evaluation.grid_after_ground_ms)},
        {"grid_with_projection_ms",
         Distribution(evaluation.grid_with_projection_ms)},
        {"polar_with_ground_ms", Distribution(evaluation.polar_with_ground_ms)},
        {"frame_samples", evaluation.frame_samples}}},
      {"timing_ms",
       {{"patchwork_mean", mean_patchwork},
        {"patchwork_p50", Quantile(evaluation.patchwork_ms, 0.50)},
        {"patchwork_p95", Quantile(evaluation.patchwork_ms, 0.95)},
        {"patchwork_p99", Quantile(evaluation.patchwork_ms, 0.99)},
        {"pipeline_mean", mean_pipeline},
        {"pipeline_p50", Quantile(evaluation.pipeline_ms, 0.50)},
        {"pipeline_p95", Quantile(evaluation.pipeline_ms, 0.95)},
        {"pipeline_p99", Quantile(evaluation.pipeline_ms, 0.99)}}}};
}

void UpdateGroundMetrics(
    const std::string& dataset, const Frame& frame,
    const GeometryPipelineResult& result,
    const apollo::lidar_traversability::PatchworkOptions& ground_options,
    Evaluation* evaluation) {
  std::vector<uint8_t> predicted_ground(frame.cloud.size(), 0);
  for (uint32_t index : result.ground.ground_indices) {
    predicted_ground[index] = 1;
  }
  for (std::size_t i = 0; i < frame.cloud.size(); ++i) {
    const uint16_t label = static_cast<uint16_t>(frame.labels[i] & 0xFFFFU);
    if (!IsValidLabel(dataset, label)) {
      ++evaluation->ignored_points;
      ++evaluation->ignored_by_raw_label[label];
      if (dataset == "semantic_kitti" && !IsKnownSemanticKitty(label)) {
        throw std::runtime_error("unmapped SemanticKITTI label " +
                                 std::to_string(label));
      }
      continue;
    }
    const bool truth = IsGround(dataset, label);
    const bool prediction = predicted_ground[i] != 0;
    evaluation->ground.Add(prediction, truth);
    const bool terrain_truth =
        truth || (dataset == "semantic_kitti" && label == 72);
    evaluation->ground_including_terrain.Add(prediction, terrain_truth);
    auto& label_stats = evaluation->ground_by_raw_label[label];
    ++label_stats[0];
    label_stats[1] += prediction;
    const double range = std::hypot(static_cast<double>(frame.cloud[i].x),
                                    static_cast<double>(frame.cloud[i].y));
    if (range > ground_options.min_range && range <= ground_options.max_range) {
      evaluation->ground_in_range.Add(prediction, truth);
      evaluation->ground_including_terrain_in_range.Add(prediction,
                                                        terrain_truth);
    }
    const auto upper =
        std::upper_bound(kRangeEdges.begin(), kRangeEdges.end(), range);
    std::size_t range_index =
        static_cast<std::size_t>(std::distance(kRangeEdges.begin(), upper) - 1);
    range_index = std::min(range_index, evaluation->by_range.size() - 1);
    evaluation->by_range[range_index].Add(prediction, truth);
    evaluation->ground_including_terrain_by_range[range_index].Add(
        prediction, terrain_truth);
  }
}

bool IsForegroundInstanceLabel(const std::string& dataset, uint16_t label,
                               bool* is_car) {
  *is_car = false;
  if (dataset == "semantic_kitti") {
    switch (label) {
      case 10:
      case 252:
        *is_car = true;
        return true;
      case 11:
      case 13:
      case 15:
      case 16:
      case 18:
      case 20:
      case 30:
      case 31:
      case 32:
      case 253:
      case 254:
      case 255:
      case 256:
      case 257:
      case 258:
      case 259:
        return true;
      default:
        return false;
    }
  }
  if (label == 7) {
    *is_car = true;
    return true;
  }
  return label == 4 || label == 5 || label == 6 || label == 21;
}

void UpdateObstacleInstanceSafety(const std::string& dataset,
                                  const Frame& frame,
                                  const GeometryPipelineResult& result,
                                  const GeometryPipelineOptions& options,
                                  Evaluation* evaluation) {
  using apollo::lidar_fusion::terrain::kMeasuredRisk;
  std::vector<uint8_t> predicted_ground(frame.cloud.size(), 0);
  for (uint32_t index : result.ground.ground_indices) {
    predicted_ground[index] = 1;
  }
  struct InstanceAcc {
    bool is_car = false;
    uint64_t points = 0;
    uint64_t ground_fp = 0;
    bool has_risk_cell = false;
  };
  std::map<uint32_t, InstanceAcc> instances;
  const auto& cfg = result.surface.config;
  for (std::size_t i = 0; i < frame.cloud.size(); ++i) {
    const uint32_t raw_full = frame.labels[i];
    const uint16_t label = static_cast<uint16_t>(raw_full & 0xFFFFU);
    const uint16_t instance_id = static_cast<uint16_t>(raw_full >> 16);
    if (instance_id == 0) {
      continue;
    }
    bool is_car = false;
    if (!IsForegroundInstanceLabel(dataset, label, &is_car)) {
      continue;
    }
    const auto& pt = frame.cloud[i];
    const double r =
        std::hypot(static_cast<double>(pt.x), static_cast<double>(pt.y));
    if (r <= options.ground.min_range || pt.x < cfg.x_min ||
        pt.x >= cfg.x_max || pt.y < cfg.y_min || pt.y >= cfg.y_max) {
      continue;
    }
    const auto ix =
        static_cast<std::size_t>((pt.x - cfg.x_min) / cfg.cell_size);
    const auto iy =
        static_cast<std::size_t>((pt.y - cfg.y_min) / cfg.cell_size);
    if (ix >= result.surface.nx || iy >= result.surface.ny) {
      continue;
    }
    const std::size_t cell_id = result.surface.CellId(ix, iy);
    auto& acc = instances[(static_cast<uint32_t>(label) << 16) | instance_id];
    acc.is_car = is_car;
    ++acc.points;
    acc.ground_fp += predicted_ground[i];
    if ((result.traversability.cells[cell_id].risk_layers & kMeasuredRisk) !=
        0) {
      acc.has_risk_cell = true;
    }
  }
  for (const auto& entry : instances) {
    const auto& acc = entry.second;
    if (acc.points < 5) {
      continue;
    }
    const auto add_to = [&](ObstacleInstanceSafety* target) {
      ++target->total_instances;
      target->instances_any_ground_fp += (acc.ground_fp > 0);
      target->instances_majority_ground_fp += (acc.ground_fp * 2 > acc.points);
      target->instances_missing_from_risk_grid += !acc.has_risk_cell;
      target->instance_points += acc.points;
      target->instance_ground_fp_points += acc.ground_fp;
    };
    add_to(&evaluation->obstacle_instances_all);
    if (acc.is_car) {
      add_to(&evaluation->obstacle_instances_car);
    }
  }
}

void UpdateCurbBoundaryMetrics(const std::string& dataset, const Frame& frame,
                               const GeometryPipelineResult& result,
                               Evaluation* sequence, Evaluation* aggregate) {
  if (!result.curb_diagnostic.has_value()) {
    return;
  }
  const auto& curb = *result.curb_diagnostic;
  const auto& cfg = result.surface.config;
  const std::size_t nx = result.surface.nx;
  const std::size_t ny = result.surface.ny;
  std::vector<uint8_t> has_road(nx * ny, 0);
  std::vector<uint8_t> has_border(nx * ny, 0);
  for (std::size_t i = 0; i < frame.cloud.size(); ++i) {
    const auto& pt = frame.cloud[i];
    if (pt.x < cfg.x_min || pt.x >= cfg.x_max || pt.y < cfg.y_min ||
        pt.y >= cfg.y_max) {
      continue;
    }
    const auto ix =
        static_cast<std::size_t>((pt.x - cfg.x_min) / cfg.cell_size);
    const auto iy =
        static_cast<std::size_t>((pt.y - cfg.y_min) / cfg.cell_size);
    if (ix >= nx || iy >= ny) {
      continue;
    }
    const std::size_t cid = result.surface.CellId(ix, iy);
    const uint16_t label = static_cast<uint16_t>(frame.labels[i] & 0xFFFFU);
    if (dataset == "semantic_kitti") {
      if (label == 40 || label == 44) {
        has_road[cid] = 1;
      } else if (label == 48 || label == 72) {
        has_border[cid] = 1;
      }
    } else {
      if (label == 22) {
        has_road[cid] = 1;
      } else if (label == 9 || label == 15 || label == 16 || label == 17) {
        has_border[cid] = 1;
      }
    }
  }
  uint64_t near_boundary_proxy = 0;
  for (const auto& candidate : curb.candidates) {
    if (candidate.x < cfg.x_min || candidate.x >= cfg.x_max ||
        candidate.y < cfg.y_min || candidate.y >= cfg.y_max) {
      continue;
    }
    const auto ix =
        static_cast<std::size_t>((candidate.x - cfg.x_min) / cfg.cell_size);
    const auto iy =
        static_cast<std::size_t>((candidate.y - cfg.y_min) / cfg.cell_size);
    bool road = false;
    bool border = false;
    for (std::size_t xx = ix == 0 ? 0 : ix - 1; xx < std::min(nx, ix + 2);
         ++xx) {
      for (std::size_t yy = iy == 0 ? 0 : iy - 1; yy < std::min(ny, iy + 2);
           ++yy) {
        const std::size_t nid = result.surface.CellId(xx, yy);
        road = road || (has_road[nid] != 0);
        border = border || (has_border[nid] != 0);
      }
    }
    if (road && border) {
      ++near_boundary_proxy;
    }
  }
  double poly_length = 0.0;
  for (const auto& poly : curb.polylines) {
    poly_length += poly.length_m;
  }
  for (auto* evaluation : {sequence, aggregate}) {
    evaluation->curb_candidate_cells += curb.candidates.size();
    evaluation->curb_polylines += curb.polylines.size();
    evaluation->curb_polyline_total_length_m += poly_length;
    evaluation->frames_with_curb_candidates += !curb.candidates.empty();
    evaluation->frames_with_curb_polylines += !curb.polylines.empty();
    evaluation->frames_with_positive_y_line += curb.positive_y.has_value();
    evaluation->frames_with_negative_y_line += curb.negative_y.has_value();
    evaluation->curb_candidates_near_road_boundary_proxy += near_boundary_proxy;
    evaluation->curb_ms.push_back(result.curb_diagnostic_elapsed_ms);
    for (const auto& candidate : curb.candidates) {
      for (const uint32_t index : candidate.point_indices) {
        const uint16_t label =
            static_cast<uint16_t>(frame.labels[index] & 0xFFFFU);
        if (IsValidLabel(dataset, label)) {
          ++evaluation->curb_points_by_raw_label[label];
        } else {
          ++evaluation->curb_ignored_points;
        }
      }
    }
  }
}

Json PredictionRecord(
    const Frame& frame, const std::string& dataset,
    const GeometryPipelineResult& result,
    const apollo::lidar_traversability::PatchworkOptions& ground_options) {
  Evaluation metrics;
  UpdateGroundMetrics(dataset, frame, result, ground_options, &metrics);
  Json cells = Json::array();
  for (std::size_t id = 0; id < result.surface.cells.size(); ++id) {
    const auto& cell = result.surface.cells[id];
    const auto& terrain = result.traversability.cells[id];
    const bool proxy =
        !result.ray_band_proxy.empty() && result.ray_band_proxy[id] != 0;
    if (cell.has_elevation || terrain.risk_layers != 0 ||
        terrain.risk_observed || proxy) {
      cells.push_back({id, terrain.terrain_candidate, terrain.risk_layers,
                       terrain.risk_constrained_candidate,
                       terrain.risk_observed, proxy});
    }
  }
  PolarBoundary polar;
  std::string error;
  if (!ExtractPolarBoundary(frame.cloud, result.ground.nonground_indices,
                            kCompareMin, kCompareMax, &polar, &error)) {
    throw std::runtime_error("prediction polar extraction failed: " + error);
  }
  Json hits = Json::array();
  for (const auto& hit : polar) {
    if (hit.observed) {
      hits.push_back(hit.point_index);
    }
  }
  Json candidates = Json::array();
  Json lines = Json::array();
  Json polylines = Json::array();
  if (result.curb_diagnostic.has_value()) {
    for (const auto& candidate : result.curb_diagnostic->candidates) {
      candidates.push_back({candidate.x, candidate.y, candidate.z});
    }
    for (const auto& poly : result.curb_diagnostic->polylines) {
      polylines.push_back(poly.vertices_xy);
    }
    for (const auto* line : {&result.curb_diagnostic->positive_y,
                             &result.curb_diagnostic->negative_y}) {
      if (line->has_value()) {
        lines.push_back({(*line)->x_begin, (*line)->y_begin, (*line)->x_end,
                         (*line)->y_end});
      }
    }
  }
  return {{"sequence", frame.sequence},
          {"frame", frame.frame_id},
          {"point_count", frame.cloud.size()},
          {"ground_indices", result.ground.ground_indices},
          {"metrics", CountsJson(metrics.ground)},
          {"metrics_in_algorithm_range", CountsJson(metrics.ground_in_range)},
          {"coverage_available", false},
          {"ray_band_proxy_available", result.ray_band_proxy_applied},
          {"demoted_ground_points", result.demoted_ground_points},
          {"grid",
           {{"x_min", result.surface.config.x_min},
            {"y_min", result.surface.config.y_min},
            {"cell_size", result.surface.config.cell_size},
            {"nx", result.surface.nx},
            {"ny", result.surface.ny},
            {"cells", std::move(cells)}}},
          {"polar_point_indices", std::move(hits)},
          {"curb_candidates", std::move(candidates)},
          {"curb_polylines", std::move(polylines)},
          {"curb_lines", std::move(lines)}};
}

GeometryPipelineOptions PipelineOptions(double sensor_height,
                                        bool curb_diagnostic,
                                        bool improved = false,
                                        bool radial_curb = false) {
  GeometryPipelineOptions options;
  options.ground.sensor_height = sensor_height;
  options.ground.max_points = kMaxPoints;
  options.surface.x_min = -50.0;
  options.surface.x_max = 50.0;
  options.surface.y_min = -50.0;
  options.surface.y_max = 50.0;
  options.surface.cell_size = 0.5;
  options.surface.expected_ground_z = -sensor_height;
  options.surface.coordinate_frame =
      "raw LiDAR frame-local XYZ; assumes z-up; no IMU gravity correction";
  options.limits.max_slope_gradient = 0.3;
  options.limits.max_roughness_m = 0.05;
  options.limits.max_step_m = 0.2;
  options.limits.max_depression_depth_m = 0.2;
  if (improved) {
    options.gate_ground_with_surface = true;
    options.all_point_obstacle_risk = true;
    options.min_obstacle_height_m = 0.15;
    options.max_obstacle_height_m = 2.5;
    options.visibility_coverage.emplace();
  }
  if (curb_diagnostic) {
    CurbDiagnosticOptions curb;
    curb.min_height_m = 0.08;
    curb.max_height_m = 0.25;
    curb.min_vertical_span_m = 0.05;
    curb.max_abs_normal_z = 0.35;
    curb.max_plane_eigenvalue_ratio = 0.2;
    curb.line_inlier_distance_m = 0.25;
    curb.max_line_gap_m = 2.0;
    curb.min_line_length_m = 2.0;
    curb.min_face_points = radial_curb ? 2 : 3;
    curb.min_line_points = 3;
    curb.max_candidates = 4096;
    curb.ransac_iterations = 64;
    if (radial_curb) {
      curb.mode = CurbExtractionMode::kRadialStepPolyline;
      curb.max_line_gap_m = 1.5;
    }
    options.curb_diagnostic = curb;
  }
  return options;
}

TraversabilityDiagnosticConfig RuntimeConfig(
    const GeometryPipelineOptions& options) {
  TraversabilityDiagnosticConfig config;
  config.set_sensor_frame("dataset_raw_assumed_z_up");
  config.set_output_channel("/offline/unused_diagnostic");
  config.set_input_is_gravity_aligned(true);
  config.set_sensor_height_m(options.ground.sensor_height);
  config.set_min_range_m(options.ground.min_range);
  config.set_max_range_m(options.ground.max_range);
  config.set_max_points(options.ground.max_points);
  config.set_x_min_m(options.surface.x_min);
  config.set_x_max_m(options.surface.x_max);
  config.set_y_min_m(options.surface.y_min);
  config.set_y_max_m(options.surface.y_max);
  config.set_cell_size_m(options.surface.cell_size);
  config.set_max_slope_gradient(options.limits.max_slope_gradient);
  config.set_max_roughness_m(options.limits.max_roughness_m);
  config.set_max_step_m(options.limits.max_step_m);
  config.set_max_depression_depth_m(options.limits.max_depression_depth_m);
  config.set_polar_min_range_m(kCompareMin);
  config.set_polar_max_range_m(kCompareMax);
  config.set_publish_point_indices(true);
  config.set_intensity_scale(kDatasetIntensityScale);
  config.set_gate_ground_with_surface(options.gate_ground_with_surface);
  config.set_all_point_obstacle_risk(options.all_point_obstacle_risk);
  config.set_min_obstacle_height_m(options.min_obstacle_height_m);
  config.set_max_obstacle_height_m(options.max_obstacle_height_m);
  config.set_enable_visibility_coverage(
      options.visibility_coverage.has_value());
  if (options.curb_diagnostic.has_value()) {
    const auto& input = *options.curb_diagnostic;
    auto* curb = config.mutable_curb();
    curb->set_min_height_m(input.min_height_m);
    curb->set_max_height_m(input.max_height_m);
    curb->set_min_vertical_span_m(input.min_vertical_span_m);
    curb->set_max_abs_normal_z(input.max_abs_normal_z);
    curb->set_max_plane_eigenvalue_ratio(input.max_plane_eigenvalue_ratio);
    curb->set_line_inlier_distance_m(input.line_inlier_distance_m);
    curb->set_max_line_gap_m(input.max_line_gap_m);
    curb->set_min_line_length_m(input.min_line_length_m);
    curb->set_min_face_points(input.min_face_points);
    curb->set_min_line_points(input.min_line_points);
    curb->set_max_candidates(input.max_candidates);
    curb->set_ransac_iterations(input.ransac_iterations);
    curb->set_mode(input.mode == CurbExtractionMode::kRadialStepPolyline
                       ? "radial_step_polyline"
                       : "cell_vertical_face");
    curb->set_radial_sectors(input.radial_sectors);
    curb->set_min_range_m(input.min_range_m);
    curb->set_max_range_m(input.max_range_m);
    curb->set_radial_step_window_m(input.radial_step_window_m);
    curb->set_overheight_veto_height_m(input.overheight_veto_height_m);
  }
  return config;
}

void VerifyRuntimeOutput(const Frame& frame,
                         const GeometryPipelineResult& geometry,
                         const TraversabilityDiagnosticFrame& output) {
  const auto fail = [] {
    throw std::runtime_error("runtime diagnostic mismatch");
  };
  if (output.point_count() != frame.cloud.size() ||
      output.coverage_available() ||
      output.ray_band_proxy_available() != geometry.ray_band_proxy_applied ||
      output.demoted_ground_points() !=
          static_cast<uint32_t>(geometry.demoted_ground_points) ||
      output.polar_bin_count() != 360 ||
      output.ground_point_index_size() !=
          static_cast<int>(geometry.ground.ground_indices.size()) ||
      output.nonground_point_index_size() !=
          static_cast<int>(geometry.ground.nonground_indices.size())) {
    fail();
  }
  for (int i = 0; i < output.ground_point_index_size(); ++i) {
    if (output.ground_point_index(i) != geometry.ground.ground_indices[i]) {
      fail();
    }
  }
  for (int i = 0; i < output.nonground_point_index_size(); ++i) {
    if (output.nonground_point_index(i) !=
        geometry.ground.nonground_indices[i]) {
      fail();
    }
  }
  std::size_t next_cell = 0;
  for (std::size_t id = 0; id < geometry.surface.cells.size(); ++id) {
    const auto& cell = geometry.surface.cells[id];
    const auto& terrain = geometry.traversability.cells[id];
    const bool proxy =
        !geometry.ray_band_proxy.empty() && geometry.ray_band_proxy[id] != 0;
    if (!cell.has_elevation && terrain.risk_layers == 0 &&
        !terrain.risk_observed && !proxy) {
      continue;
    }
    if (next_cell >= static_cast<std::size_t>(output.cells_size())) {
      fail();
    }
    const auto& entry = output.cells(static_cast<int>(next_cell++));
    if (entry.id() != id || entry.risk_layers() != terrain.risk_layers ||
        entry.terrain_candidate() != terrain.terrain_candidate ||
        entry.risk_observed() != terrain.risk_observed ||
        entry.ray_band_proxy() != proxy ||
        entry.risk_constrained_candidate() !=
            terrain.risk_constrained_candidate ||
        entry.has_elevation_z_m() != cell.has_elevation ||
        (cell.has_elevation && entry.elevation_z_m() != cell.elevation_z)) {
      fail();
    }
  }
  if (next_cell != static_cast<std::size_t>(output.cells_size())) {
    fail();
  }
  PolarBoundary polar;
  std::string error;
  if (!ExtractPolarBoundary(frame.cloud, geometry.ground.nonground_indices,
                            kCompareMin, kCompareMax, &polar, &error)) {
    throw std::runtime_error("runtime oracle polar extraction failed: " +
                             error);
  }
  std::size_t next_hit = 0;
  for (std::size_t i = 0; i < polar.size(); ++i) {
    if (!polar[i].observed) {
      continue;
    }
    if (next_hit >= static_cast<std::size_t>(output.polar_hits_size())) {
      fail();
    }
    const auto& hit = output.polar_hits(static_cast<int>(next_hit++));
    if (hit.bin() != i || hit.source_point_index() != polar[i].point_index ||
        hit.distance_m() != polar[i].distance) {
      fail();
    }
  }
  if (next_hit != static_cast<std::size_t>(output.polar_hits_size()) ||
      output.curb_diagnostic_enabled() !=
          geometry.curb_diagnostic.has_value()) {
    fail();
  }
  if (geometry.curb_diagnostic.has_value()) {
    const auto& curb = *geometry.curb_diagnostic;
    if (output.curb_candidates_size() !=
            static_cast<int>(curb.candidates.size()) ||
        output.curb_polylines_size() !=
            static_cast<int>(curb.polylines.size()) ||
        output.has_positive_y_line() != curb.positive_y.has_value() ||
        output.has_negative_y_line() != curb.negative_y.has_value()) {
      fail();
    }
    for (int i = 0; i < output.curb_candidates_size(); ++i) {
      const auto& actual = output.curb_candidates(i);
      const auto& expected = curb.candidates[i];
      if (actual.cell_id() != expected.cell_id || actual.x_m() != expected.x ||
          actual.y_m() != expected.y || actual.z_m() != expected.z ||
          actual.relative_height_m() != expected.height_m ||
          actual.normal_x() != expected.normal_x ||
          actual.normal_y() != expected.normal_y ||
          actual.normal_z() != expected.normal_z ||
          actual.source_point_index_size() !=
              static_cast<int>(expected.point_indices.size())) {
        fail();
      }
      for (int j = 0; j < actual.source_point_index_size(); ++j) {
        if (actual.source_point_index(j) != expected.point_indices[j]) {
          fail();
        }
      }
    }
    const auto check_line = [&fail](const DiagnosticCurbLine& actual,
                                    const CurbLine& expected) {
      if (actual.x_begin_m() != expected.x_begin ||
          actual.y_begin_m() != expected.y_begin ||
          actual.x_end_m() != expected.x_end ||
          actual.y_end_m() != expected.y_end ||
          actual.candidate_index_size() !=
              static_cast<int>(expected.candidate_indices.size())) {
        fail();
      }
      for (int i = 0; i < actual.candidate_index_size(); ++i) {
        if (actual.candidate_index(i) != expected.candidate_indices[i]) {
          fail();
        }
      }
    };
    if (curb.positive_y.has_value()) {
      check_line(output.positive_y_line(), *curb.positive_y);
    }
    if (curb.negative_y.has_value()) {
      check_line(output.negative_y_line(), *curb.negative_y);
    }
  }
}

void EvaluateSyntheticTilt(const Frame& frame, const std::string& dataset,
                           const GeometryPipelineResult& baseline,
                           const GeometryPipelineResult& unaligned,
                           const TraversabilityDiagnosticFrame& aligned,
                           const std::vector<PointXYZI>& tilted, double cosine,
                           double sine, SyntheticTiltEvaluation* result) {
  if (!aligned.gravity_alignment_applied() || aligned.coverage_available() ||
      !aligned.point_indices_included() ||
      aligned.point_count() != frame.cloud.size() ||
      tilted.size() != frame.cloud.size()) {
    throw std::runtime_error("invalid synthetic gravity adapter result");
  }
  std::vector<uint8_t> reference(frame.cloud.size(), 0);
  std::vector<uint8_t> raw(frame.cloud.size(), 0);
  std::vector<uint8_t> corrected(frame.cloud.size(), 0);
  for (uint32_t index : baseline.ground.ground_indices) {
    reference.at(index) = 1;
  }
  for (uint32_t index : unaligned.ground.ground_indices) {
    raw.at(index) = 1;
  }
  for (uint32_t index : aligned.ground_point_index()) {
    corrected.at(index) = 1;
  }
  result->frames = 1;
  result->points = frame.cloud.size();
  for (std::size_t i = 0; i < frame.cloud.size(); ++i) {
    result->unaligned_partition_changes += raw[i] != reference[i];
    result->aligned_partition_changes += corrected[i] != reference[i];
    const float x =
        static_cast<float>(cosine * tilted[i].x + sine * tilted[i].z);
    const float z =
        static_cast<float>(-sine * tilted[i].x + cosine * tilted[i].z);
    const double error = std::hypot(static_cast<double>(x) - frame.cloud[i].x,
                                    static_cast<double>(z) - frame.cloud[i].z);
    result->round_trip_error_sum_m += error;
    result->round_trip_error_max_m =
        std::max(result->round_trip_error_max_m, error);
    const uint16_t label = static_cast<uint16_t>(frame.labels[i] & 0xFFFFU);
    if (!IsValidLabel(dataset, label)) {
      continue;
    }
    const bool road = IsGround(dataset, label);
    const bool terrain = road || (dataset == "semantic_kitti" && label == 72);
    result->unaligned_road_ground.Add(raw[i] != 0, road);
    result->aligned_road_ground.Add(corrected[i] != 0, road);
    result->unaligned_ground_including_terrain.Add(raw[i] != 0, terrain);
    result->aligned_ground_including_terrain.Add(corrected[i] != 0, terrain);
  }
  result->unaligned_changed_frames = result->unaligned_partition_changes != 0;
  result->aligned_changed_frames = result->aligned_partition_changes != 0;
  result->unaligned_pipeline_ms.push_back(unaligned.elapsed_ms);
  result->aligned_adapter_ms.push_back(aligned.adapter_elapsed_ms());
  result->frame_samples.push_back(
      {{"sequence", frame.sequence},
       {"frame", frame.frame_id},
       {"points", frame.cloud.size()},
       {"unaligned_partition_changes", result->unaligned_partition_changes},
       {"aligned_partition_changes", result->aligned_partition_changes},
       {"round_trip_max_error_m", result->round_trip_error_max_m}});
}

void MergeSyntheticTilt(const SyntheticTiltEvaluation& from,
                        SyntheticTiltEvaluation* to) {
  to->frames += from.frames;
  to->points += from.points;
  to->unaligned_partition_changes += from.unaligned_partition_changes;
  to->aligned_partition_changes += from.aligned_partition_changes;
  to->unaligned_changed_frames += from.unaligned_changed_frames;
  to->aligned_changed_frames += from.aligned_changed_frames;
  to->unaligned_road_ground += from.unaligned_road_ground;
  to->aligned_road_ground += from.aligned_road_ground;
  to->unaligned_ground_including_terrain +=
      from.unaligned_ground_including_terrain;
  to->aligned_ground_including_terrain += from.aligned_ground_including_terrain;
  to->round_trip_error_sum_m += from.round_trip_error_sum_m;
  to->round_trip_error_max_m =
      std::max(to->round_trip_error_max_m, from.round_trip_error_max_m);
  to->unaligned_pipeline_ms.push_back(from.unaligned_pipeline_ms.at(0));
  to->aligned_adapter_ms.push_back(from.aligned_adapter_ms.at(0));
  to->frame_samples.push_back(from.frame_samples.at(0));
}

void RecordFrameEvaluation(const std::string& dataset, const Frame& frame,
                           const GeometryPipelineResult& result,
                           const GeometryPipelineOptions& options,
                           Evaluation* sequence, Evaluation* aggregate) {
  UpdateCurbBoundaryMetrics(dataset, frame, result, sequence, aggregate);
  Evaluation comparison;
  UpdateComparison(frame, dataset, result, &comparison);
  MergeComparison(comparison, sequence);
  MergeComparison(comparison, aggregate);
  UpdateGroundMetrics(dataset, frame, result, options.ground, sequence);
  UpdateGroundMetrics(dataset, frame, result, options.ground, aggregate);
  UpdateObstacleInstanceSafety(dataset, frame, result, options, sequence);
  UpdateObstacleInstanceSafety(dataset, frame, result, options, aggregate);

  const uint64_t candidate_cells = static_cast<uint64_t>(std::count_if(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const auto& cell) { return cell.terrain_candidate; }));
  const uint64_t observed_cells = static_cast<uint64_t>(std::count_if(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const auto& cell) { return cell.risk_observed; }));
  const uint64_t risk_constrained_cells = static_cast<uint64_t>(std::count_if(
      result.traversability.cells.begin(), result.traversability.cells.end(),
      [](const auto& cell) { return cell.risk_constrained_candidate; }));
  const uint64_t ray_band_proxy_cells = static_cast<uint64_t>(std::count(
      result.ray_band_proxy.begin(), result.ray_band_proxy.end(), 1));

  using RootStatus = apollo::lidar_fusion::terrain::TraversabilityStatus;
  for (auto* evaluation : {sequence, aggregate}) {
    ++evaluation->frames;
    evaluation->points += frame.cloud.size();
    evaluation->demoted_ground_points += result.demoted_ground_points;
    evaluation->geometry_candidate_cells += candidate_cells;
    evaluation->risk_observed_cells += observed_cells;
    evaluation->risk_constrained_candidate_cells += risk_constrained_cells;
    evaluation->ray_band_proxy_cells += ray_band_proxy_cells;
    evaluation->geometry_blocked_cells += result.measured_obstacle_cells;
    if (result.traversability.overall_status ==
        RootStatus::kObservedRootConnected) {
      ++evaluation->observed_root_connected_frames;
    } else if (result.traversability.overall_status ==
               RootStatus::kObservedRootVetoed) {
      ++evaluation->observed_root_vetoed_frames;
    } else {
      ++evaluation->unknown_root_frames;
    }
    evaluation->patchwork_ms.push_back(result.ground.elapsed_ms);
    evaluation->pipeline_ms.push_back(result.elapsed_ms);
    evaluation->surface_input_ms.push_back(result.surface_input_elapsed_ms);
    evaluation->surface_estimation_ms.push_back(
        result.surface_estimation_elapsed_ms);
    evaluation->risk_grid_ms.push_back(result.risk_grid_elapsed_ms);
    evaluation->ray_band_proxy_ms.push_back(result.ray_band_proxy_elapsed_ms);
    evaluation->classification_ms.push_back(result.classification_elapsed_ms);
  }
}

void Usage() {
  std::cerr
      << "Usage: patchwork_dataset_evaluator --stdin "
         "--dataset semantic_kitti|semantic_poss "
         "[--sensor-height METERS] [--curb-diagnostics] [--radial-curb] "
         "[--improved] [--ab-compare] "
         "[--runtime-diagnostic] [--synthetic-gravity-tilt-degrees DEGREES] "
         "[--prediction-stream]\n"
         "Input stream: FRAME sequence frame_id point_count\\n, "
         "point_count float32[4] XYZI records, point_count uint32 labels, "
         "newline; finish with END\\n.\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    std::string dataset;
    double sensor_height = 1.73;
    bool use_stdin = false;
    bool curb_diagnostic = false;
    bool radial_curb = false;
    bool improved = false;
    bool ab_compare = false;
    bool runtime_diagnostic = false;
    bool prediction_stream = false;
    std::optional<double> synthetic_tilt_degrees;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--stdin") {
        use_stdin = true;
      } else if (arg == "--curb-diagnostics") {
        curb_diagnostic = true;
      } else if (arg == "--radial-curb") {
        radial_curb = true;
      } else if (arg == "--improved") {
        improved = true;
      } else if (arg == "--ab-compare") {
        ab_compare = true;
      } else if (arg == "--runtime-diagnostic") {
        runtime_diagnostic = true;
      } else if (arg == "--prediction-stream") {
        prediction_stream = true;
      } else if (arg == "--synthetic-gravity-tilt-degrees" && i + 1 < argc) {
        synthetic_tilt_degrees = std::stod(argv[++i]);
      } else if (arg == "--dataset" && i + 1 < argc) {
        dataset = argv[++i];
      } else if (arg == "--sensor-height" && i + 1 < argc) {
        sensor_height = std::stod(argv[++i]);
      } else {
        Usage();
        return 2;
      }
    }
    if (!use_stdin ||
        (dataset != "semantic_kitti" && dataset != "semantic_poss") ||
        !std::isfinite(sensor_height) || sensor_height <= 0.0 ||
        (ab_compare && improved) ||
        (synthetic_tilt_degrees.has_value() &&
         (!runtime_diagnostic || !std::isfinite(*synthetic_tilt_degrees) ||
          std::abs(*synthetic_tilt_degrees) >= 180.0))) {
      Usage();
      return 2;
    }

    static_assert(sizeof(PointXYZI) == 4 * sizeof(float),
                  "point stream requires a packed XYZI record");
    static_assert(sizeof(uint32_t) == 4, "labels must be uint32");

    const bool primary_radial_curb = radial_curb || improved;
    const auto primary_options = PipelineOptions(sensor_height, curb_diagnostic,
                                                 improved, primary_radial_curb);
    const auto improved_options =
        PipelineOptions(sensor_height, curb_diagnostic, true, true);

    std::map<std::string, Evaluation> sequences;
    Evaluation aggregate;
    std::map<std::string, Evaluation> ab_sequences;
    Evaluation ab_aggregate;
    std::string current_sequence;
    std::unique_ptr<GeometryTraversabilityPipeline> pipeline;
    std::unique_ptr<GeometryTraversabilityPipeline> improved_pipeline;
    std::unique_ptr<DiagnosticAdapter> adapter;
    std::unique_ptr<GeometryTraversabilityPipeline> unaligned_pipeline;
    std::unique_ptr<DiagnosticAdapter> aligned_adapter;
    if (synthetic_tilt_degrees.has_value()) {
      aggregate.synthetic_tilt.emplace();
    }
    Frame frame;
    bool end_seen = false;
    while (true) {
      if (!ReadFrame(&std::cin, &frame, &end_seen)) {
        break;
      }
      if (current_sequence != frame.sequence) {
        current_sequence = frame.sequence;
        pipeline = std::make_unique<GeometryTraversabilityPipeline>();
        std::string error;
        if (!pipeline->Init(primary_options, &error)) {
          throw std::runtime_error("pipeline initialization failed: " + error);
        }
        if (ab_compare) {
          improved_pipeline =
              std::make_unique<GeometryTraversabilityPipeline>();
          if (!improved_pipeline->Init(improved_options, &error)) {
            throw std::runtime_error(
                "improved A/B pipeline initialization failed: " + error);
          }
        }
        if (runtime_diagnostic) {
          adapter = std::make_unique<DiagnosticAdapter>();
          if (!adapter->Init(RuntimeConfig(primary_options), &error)) {
            throw std::runtime_error(
                "diagnostic adapter initialization failed: " + error);
          }
        }
        if (synthetic_tilt_degrees.has_value()) {
          unaligned_pipeline =
              std::make_unique<GeometryTraversabilityPipeline>();
          aligned_adapter = std::make_unique<DiagnosticAdapter>();
          auto config = RuntimeConfig(primary_options);
          config.set_input_is_gravity_aligned(false);
          config.set_gravity_channel("/offline/synthetic_gravity");
          config.set_aligned_frame("dataset_synthetic_aligned");
          config.set_max_gravity_skew_sec(0.0);
          if (!unaligned_pipeline->Init(primary_options, &error) ||
              !aligned_adapter->Init(config, &error)) {
            throw std::runtime_error(
                "synthetic gravity initialization failed: " + error);
          }
        }
      }
      apollo::drivers::PointCloud runtime_cloud;
      if (runtime_diagnostic) {
        runtime_cloud.set_frame_id("dataset_raw_assumed_z_up");
        runtime_cloud.mutable_header()->set_frame_id(runtime_cloud.frame_id());
        runtime_cloud.set_measurement_time(1600000000.0 + aggregate.frames);
        for (auto& point : frame.cloud) {
          const double encoded_intensity =
              std::round(point.intensity / kDatasetIntensityScale);
          if (!std::isfinite(encoded_intensity) || encoded_intensity < 0 ||
              encoded_intensity >
                  static_cast<double>(std::numeric_limits<uint32_t>::max())) {
            throw std::runtime_error("dataset intensity is outside uint32");
          }
          auto* converted = runtime_cloud.add_point();
          converted->set_x(point.x);
          converted->set_y(point.y);
          converted->set_z(point.z);
          converted->set_intensity(static_cast<uint32_t>(encoded_intensity));
          point.intensity = static_cast<float>(converted->intensity() *
                                               kDatasetIntensityScale);
        }
      }
      GeometryPipelineResult result;
      std::string error;
      if (!pipeline->Process(frame.cloud, &result, &error)) {
        throw std::runtime_error("frame " + frame.sequence + "/" +
                                 frame.frame_id + " failed: " + error);
      }
      Evaluation& sequence = sequences[frame.sequence];
      if (runtime_diagnostic) {
        TraversabilityDiagnosticFrame runtime_output;
        if (!adapter->Process(runtime_cloud, &runtime_output, &error)) {
          throw std::runtime_error("diagnostic adapter failed: " + error);
        }
        VerifyRuntimeOutput(frame, result, runtime_output);
        sequence.runtime_adapter_ms.push_back(
            runtime_output.adapter_elapsed_ms());
        aggregate.runtime_adapter_ms.push_back(
            runtime_output.adapter_elapsed_ms());
      }
      if (synthetic_tilt_degrees.has_value()) {
        constexpr double kPi = 3.14159265358979323846;
        const double radians = *synthetic_tilt_degrees * kPi / 180.0;
        const double cosine = std::cos(radians);
        const double sine = std::sin(radians);
        apollo::drivers::PointCloud rotated_cloud = runtime_cloud;
        std::vector<PointXYZI> tilted;
        tilted.reserve(frame.cloud.size());
        for (int i = 0; i < rotated_cloud.point_size(); ++i) {
          auto* point = rotated_cloud.mutable_point(i);
          const auto& original = frame.cloud[static_cast<std::size_t>(i)];
          point->set_x(
              static_cast<float>(cosine * original.x - sine * original.z));
          point->set_z(
              static_cast<float>(sine * original.x + cosine * original.z));
          tilted.push_back(
              {point->x(), point->y(), point->z(), original.intensity});
        }
        GeometryPipelineResult unaligned_result;
        if (!unaligned_pipeline->Process(tilted, &unaligned_result, &error)) {
          throw std::runtime_error("synthetic unaligned processing failed: " +
                                   error);
        }
        CalibratedGravityDirection gravity;
        gravity.set_sensor_frame(runtime_cloud.frame_id());
        gravity.set_timestamp_sec(runtime_cloud.measurement_time());
        gravity.set_up_x(-sine);
        gravity.set_up_y(0.0);
        gravity.set_up_z(cosine);
        gravity.set_valid(true);
        gravity.set_calibration_version("synthetic-rotation");
        TraversabilityDiagnosticFrame aligned_result;
        if (!aligned_adapter->Process(rotated_cloud, &aligned_result, &error,
                                      &gravity)) {
          throw std::runtime_error("synthetic aligned processing failed: " +
                                   error);
        }
        SyntheticTiltEvaluation tilt_result;
        EvaluateSyntheticTilt(frame, dataset, result, unaligned_result,
                              aligned_result, tilted, cosine, sine,
                              &tilt_result);
        if (!sequence.synthetic_tilt.has_value()) {
          sequence.synthetic_tilt.emplace();
        }
        MergeSyntheticTilt(tilt_result, &*sequence.synthetic_tilt);
        MergeSyntheticTilt(tilt_result, &*aggregate.synthetic_tilt);
      }
      RecordFrameEvaluation(dataset, frame, result, primary_options, &sequence,
                            &aggregate);
      if (ab_compare) {
        GeometryPipelineResult ab_result;
        if (!improved_pipeline->Process(frame.cloud, &ab_result, &error)) {
          throw std::runtime_error("improved A/B frame " + frame.sequence +
                                   "/" + frame.frame_id + " failed: " + error);
        }
        RecordFrameEvaluation(dataset, frame, ab_result, improved_options,
                              &ab_sequences[frame.sequence], &ab_aggregate);
      }
      if (prediction_stream) {
        std::cout << "PREDICTION_JSON "
                  << PredictionRecord(frame, dataset, result,
                                      primary_options.ground)
                         .dump()
                  << std::endl;
      }
    }
    if (!end_seen) {
      throw std::runtime_error("evaluation stream ended without END marker");
    }
    if (aggregate.frames == 0) {
      throw std::runtime_error("evaluation stream contains no frames");
    }

    Json sequence_results = Json::object();
    for (const auto& sequence : sequences) {
      sequence_results[sequence.first] = EvaluationJson(sequence.second);
    }
    Json ab_sequence_results = Json::object();
    if (ab_compare) {
      for (const auto& sequence : ab_sequences) {
        ab_sequence_results[sequence.first] = EvaluationJson(sequence.second);
      }
    }
    Json report = {
        {"schema", "PATCHWORK_GEOMETRY_EVAL_V4"},
        {"dataset", dataset},
        {"sensor_height_m", sensor_height},
        {"curb_diagnostics_enabled", curb_diagnostic},
        {"radial_curb_enabled", primary_radial_curb},
        {"improved_pipeline_enabled", improved},
        {"ab_compare_enabled", ab_compare},
        {"runtime_diagnostic_enabled", runtime_diagnostic},
        {"synthetic_gravity_tilt_degrees", synthetic_tilt_degrees.has_value()
                                               ? Json(*synthetic_tilt_degrees)
                                               : Json(nullptr)},
        {"synthetic_gravity_contract",
         "When enabled, rotate the assumed-z-up dataset around its LiDAR "
         "origin by negative pitch, process without correction, then use an "
         "ideal matching gravity-up direction to align and process a separate "
         "adapter. Each arm retains its own adaptive state per sequence. "
         "Ground partition changes compare against the original input; float "
         "round-trip error is separately reported. Semantic ground labels are "
         "proxies, not real IMU or traversability ground truth."},
        {"runtime_diagnostic_contract",
         "Offline in-process adapter comparison, not Cyber transport. Dataset "
         "XYZ is assumed z-up without IMU; artificial increasing timestamps "
         "are used and intensity is quantized to uint32 with scale 0.0001 "
         "for both paths. "
         "No coverage or FREE is produced."},
        {"curb_diagnostics_contract",
         "Experimental local vertical-face candidates and straight-line fits; "
         "cells with observed points above max height are vetoed; not curb "
         "truth or a safety boundary. Demo parameters: height "
         "[0.08,0.25]m, vertical span 0.05m, |normal.z| <= 0.35, "
         "plane eigenvalue ratio <= 0.2, line tolerance 0.25m, max gap 2m, "
         "min length 2m, >=3 face points, >=3 line cells, 64 trials, "
         "4096 candidate limit. Sides are sign of frame-local y."},
        {"input_contract",
         "raw XYZI in LiDAR-local meters; z-up assumption; no IMU gravity "
         "alignment or motion compensation"},
        {"ground_truth_contract",
         dataset == "semantic_kitti"
             ? "SemanticKITTI raw labels 40/44/48/49/60 are ground; "
               "raw 0/1/52/99 excluded; 72 terrain is non-ground"
             : "SemanticPOSS raw label 22 is ground; unlabeled 0 and "
               "unlisted raw IDs excluded"},
        {"ground_including_terrain_contract",
         "Same labels as ground_segmentation plus SemanticKITTI raw 72; "
         "identical to ground_segmentation for SemanticPOSS"},
        {"ground_algorithm_range_contract",
         "Scores valid semantic labels only where horizontal radius is "
         "> 2.7m and <= 80m. Out-of-range returns are classified "
         "non-ground by upstream without ground estimation. A zero metric "
         "denominator is represented as zero."},
        {"traversability_contract",
         "terrain_candidate is geometric surface evidence only; risk coverage "
         "is unavailable in single-scan datasets, so "
         "risk_constrained_candidate "
         "and FREE are never emitted. ray_band_proxy_cells counts discrete "
         "ray-band intersections, not validated coverage."},
        {"comparison_contract",
         "Diagnostic nearest non-ground return per 1-degree bin, range "
         "[2.7,40)m. Grid projects centers of measured-risk cells; oracle "
         "uses labeled non-ground returns, excluding KITTI terrain (72). "
         "No hit means unknown, not free. Absolute errors use oracle-hit "
         "bins with a predicted hit, and 0.5m is a diagnostic tolerance. "
         "Timing excludes labels and IO; grid and polar functionality differ. "
         "When enabled, curb diagnostics are included only in grid timings."},
        {"aggregate", EvaluationJson(aggregate)},
        {"sequences", std::move(sequence_results)}};
    if (ab_compare) {
      report["ab_improved"] = {
          {"aggregate", EvaluationJson(ab_aggregate)},
          {"sequences", std::move(ab_sequence_results)},
      };
    }
    std::cout << "PATCHWORK_EVAL_JSON " << report.dump() << '\n';
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << "patchwork dataset evaluation failed: " << exception.what()
              << '\n';
    return 1;
  }
}
