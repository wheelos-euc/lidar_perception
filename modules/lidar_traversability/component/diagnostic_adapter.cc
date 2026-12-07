// Copyright 2026 WheelOS. All Rights Reserved.
// SPDX-License-Identifier: Apache-2.0

#include "modules/lidar_traversability/component/diagnostic_adapter.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/Geometry"

#include "modules/lidar_traversability/core/polar_boundary.h"

namespace apollo {
namespace lidar_traversability {
namespace {

bool Fail(const std::string& message, std::string* error) {
  if (error != nullptr) {
    *error = message;
  }
  return false;
}

bool MakeOptions(const TraversabilityDiagnosticConfig& config,
                 GeometryPipelineOptions* options, std::string* error) {
  if (!config.has_sensor_frame() || config.sensor_frame().empty() ||
      !config.has_output_channel() || config.output_channel().empty() ||
      !config.has_input_is_gravity_aligned() || !config.has_sensor_height_m() ||
      !config.has_min_range_m() || !config.has_max_range_m() ||
      !config.has_max_points() || !config.has_x_min_m() ||
      !config.has_x_max_m() || !config.has_y_min_m() || !config.has_y_max_m() ||
      !config.has_cell_size_m() || !config.has_max_slope_gradient() ||
      !config.has_max_roughness_m() || !config.has_max_step_m() ||
      !config.has_max_depression_depth_m() || !config.has_polar_min_range_m() ||
      !config.has_polar_max_range_m() || !config.has_publish_point_indices() ||
      !config.has_intensity_scale()) {
    return Fail("diagnostic configuration is incomplete", error);
  }
  if (!config.input_is_gravity_aligned() &&
      (!config.has_gravity_channel() || config.gravity_channel().empty() ||
       !config.has_aligned_frame() || config.aligned_frame().empty() ||
       config.aligned_frame() == config.sensor_frame() ||
       !config.has_max_gravity_skew_sec() ||
       !std::isfinite(config.max_gravity_skew_sec()) ||
       config.max_gravity_skew_sec() < 0.0 ||
       config.max_gravity_skew_sec() > 9000000000.0)) {
    return Fail("gravity channel, aligned frame or skew is invalid", error);
  }
  if (config.input_is_gravity_aligned() &&
      (config.has_gravity_channel() || config.has_aligned_frame() ||
       config.has_max_gravity_skew_sec())) {
    return Fail("gravity options conflict with already-aligned input", error);
  }
  if (!std::isfinite(config.polar_min_range_m()) ||
      !std::isfinite(config.polar_max_range_m()) ||
      config.polar_min_range_m() < config.min_range_m() ||
      config.polar_max_range_m() > config.max_range_m() ||
      config.polar_max_range_m() <= config.polar_min_range_m() ||
      !std::isfinite(config.max_slope_gradient()) ||
      config.max_slope_gradient() <= 0.0 ||
      !std::isfinite(config.max_roughness_m()) ||
      config.max_roughness_m() <= 0.0 || !std::isfinite(config.max_step_m()) ||
      config.max_step_m() <= 0.0 ||
      !std::isfinite(config.max_depression_depth_m()) ||
      config.max_depression_depth_m() <= 0.0) {
    return Fail("invalid diagnostic range or terrain limits", error);
  }
  if (!std::isfinite(config.intensity_scale()) ||
      config.intensity_scale() <= 0.0) {
    return Fail("diagnostic intensity scale must be finite and positive",
                error);
  }
  const float polar_min = static_cast<float>(config.polar_min_range_m());
  const float polar_max = static_cast<float>(config.polar_max_range_m());
  if (!std::isfinite(polar_min) || !std::isfinite(polar_max) ||
      polar_min < 0.0F || polar_max <= polar_min) {
    return Fail("diagnostic polar range is not representable as float", error);
  }
  options->ground.sensor_height = config.sensor_height_m();
  options->ground.min_range = config.min_range_m();
  options->ground.max_range = config.max_range_m();
  options->ground.max_points = config.max_points();
  options->surface.x_min = config.x_min_m();
  options->surface.x_max = config.x_max_m();
  options->surface.y_min = config.y_min_m();
  options->surface.y_max = config.y_max_m();
  options->surface.cell_size = config.cell_size_m();
  options->surface.expected_ground_z = -config.sensor_height_m();
  options->surface.coordinate_frame = config.input_is_gravity_aligned()
                                          ? config.sensor_frame()
                                          : config.aligned_frame();
  options->limits = {config.max_slope_gradient(), config.max_roughness_m(),
                     config.max_step_m(), config.max_depression_depth_m()};
  options->gate_ground_with_surface = config.has_gate_ground_with_surface() &&
                                      config.gate_ground_with_surface();
  options->all_point_obstacle_risk =
      config.has_all_point_obstacle_risk() && config.all_point_obstacle_risk();
  if (config.has_min_obstacle_height_m()) {
    options->min_obstacle_height_m = config.min_obstacle_height_m();
  }
  if (config.has_max_obstacle_height_m()) {
    options->max_obstacle_height_m = config.max_obstacle_height_m();
  }
  if (config.has_enable_visibility_coverage() &&
      config.enable_visibility_coverage()) {
    options->visibility_coverage.emplace();
  }
  if (config.has_curb()) {
    const auto& input = config.curb();
    if (!input.has_min_height_m() || !input.has_max_height_m() ||
        !input.has_min_vertical_span_m() || !input.has_max_abs_normal_z() ||
        !input.has_max_plane_eigenvalue_ratio() ||
        !input.has_line_inlier_distance_m() || !input.has_max_line_gap_m() ||
        !input.has_min_line_length_m() || !input.has_min_face_points() ||
        !input.has_min_line_points() || !input.has_max_candidates() ||
        !input.has_ransac_iterations()) {
      return Fail("curb diagnostic configuration is incomplete", error);
    }
    CurbDiagnosticOptions curb;
    curb.min_height_m = input.min_height_m();
    curb.max_height_m = input.max_height_m();
    curb.min_vertical_span_m = input.min_vertical_span_m();
    curb.max_abs_normal_z = input.max_abs_normal_z();
    curb.max_plane_eigenvalue_ratio = input.max_plane_eigenvalue_ratio();
    curb.line_inlier_distance_m = input.line_inlier_distance_m();
    curb.max_line_gap_m = input.max_line_gap_m();
    curb.min_line_length_m = input.min_line_length_m();
    curb.min_face_points = input.min_face_points();
    curb.min_line_points = input.min_line_points();
    curb.max_candidates = input.max_candidates();
    curb.ransac_iterations = input.ransac_iterations();
    if (input.has_mode()) {
      if (input.mode() == "cell_vertical_face") {
        curb.mode = CurbExtractionMode::kCellVerticalFace;
      } else if (input.mode() == "radial_step_polyline") {
        curb.mode = CurbExtractionMode::kRadialStepPolyline;
      } else {
        return Fail("unsupported curb diagnostic mode", error);
      }
    }
    if (input.has_radial_sectors()) {
      curb.radial_sectors = input.radial_sectors();
    }
    if (input.has_min_range_m()) {
      curb.min_range_m = input.min_range_m();
    }
    if (input.has_max_range_m()) {
      curb.max_range_m = input.max_range_m();
    }
    if (input.has_radial_step_window_m()) {
      curb.radial_step_window_m = input.radial_step_window_m();
    }
    if (input.has_overheight_veto_height_m()) {
      curb.overheight_veto_height_m = input.overheight_veto_height_m();
    }
    options->curb_diagnostic = curb;
  }
  return true;
}

void FillLine(const CurbLine& source, DiagnosticCurbLine* output) {
  output->set_x_begin_m(source.x_begin);
  output->set_y_begin_m(source.y_begin);
  output->set_x_end_m(source.x_end);
  output->set_y_end_m(source.y_end);
  for (std::size_t id : source.candidate_indices) {
    output->add_candidate_index(static_cast<uint32_t>(id));
  }
}

bool ToNanoseconds(double seconds, uint64_t* result) {
  if (!std::isfinite(seconds) || seconds < 0.0 || seconds > 9000000000.0) {
    return false;
  }
  double integral = 0.0;
  const double fraction = std::modf(seconds, &integral);
  *result = static_cast<uint64_t>(integral) * 1000000000ULL +
            static_cast<uint64_t>(std::llround(fraction * 1000000000.0));
  return true;
}

}  // namespace

bool DiagnosticAdapter::Init(const TraversabilityDiagnosticConfig& config,
                             std::string* error) {
  std::lock_guard<std::mutex> lock(mutex_);
  initialized_ = false;
  GeometryPipelineOptions options;
  if (!MakeOptions(config, &options, error) ||
      !pipeline_.Init(options, error)) {
    return false;
  }
  config_ = config;
  options_ = options;
  last_timestamp_.reset();
  initialized_ = true;
  return true;
}

bool DiagnosticAdapter::Process(const drivers::PointCloud& cloud,
                                TraversabilityDiagnosticFrame* result,
                                std::string* error,
                                const CalibratedGravityDirection* gravity) {
  const auto start = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!initialized_ || result == nullptr) {
    return Fail("diagnostic adapter is not initialized or output is null",
                error);
  }
  if (!cloud.has_header() || !cloud.has_frame_id() ||
      cloud.frame_id() != config_.sensor_frame() ||
      (cloud.header().has_frame_id() && !cloud.header().frame_id().empty() &&
       cloud.header().frame_id() != cloud.frame_id()) ||
      !cloud.has_measurement_time() ||
      !std::isfinite(cloud.measurement_time()) ||
      cloud.measurement_time() <= 0.0 ||
      (last_timestamp_.has_value() &&
       cloud.measurement_time() <= *last_timestamp_) ||
      static_cast<std::size_t>(cloud.point_size()) >
          options_.ground.max_points) {
    return Fail("point cloud frame, time, order or size is invalid", error);
  }
  GravitySample gravity_sample;
  uint64_t scan_time_ns = 0;
  if (!config_.input_is_gravity_aligned()) {
    uint64_t skew_ns = 0;
    if (gravity == nullptr || !gravity->has_valid() || !gravity->valid() ||
        !gravity->has_sensor_frame() ||
        gravity->sensor_frame() != config_.sensor_frame() ||
        !gravity->has_calibration_version() ||
        gravity->calibration_version().empty() ||
        !gravity->has_timestamp_sec() || !gravity->has_up_x() ||
        !gravity->has_up_y() || !gravity->has_up_z() ||
        !ToNanoseconds(cloud.measurement_time(), &scan_time_ns) ||
        !ToNanoseconds(gravity->timestamp_sec(),
                       &gravity_sample.timestamp_ns) ||
        gravity->timestamp_sec() <= 0.0 ||
        !ToNanoseconds(config_.max_gravity_skew_sec(), &skew_ns) ||
        std::abs(gravity->timestamp_sec() - cloud.measurement_time()) >
            config_.max_gravity_skew_sec()) {
      return Fail("missing or invalid calibrated gravity sample", error);
    }
    gravity_sample.up = {gravity->up_x(), gravity->up_y(), gravity->up_z()};
    gravity_sample.max_skew_ns = skew_ns;
    const Eigen::Vector3d up(gravity->up_x(), gravity->up_y(), gravity->up_z());
    const double norm = up.stableNorm();
    const uint64_t skew = scan_time_ns >= gravity_sample.timestamp_ns
                              ? scan_time_ns - gravity_sample.timestamp_ns
                              : gravity_sample.timestamp_ns - scan_time_ns;
    if (!up.allFinite() || !std::isfinite(norm) || norm < 1e-12 ||
        up.z() / norm <= -1.0 + 1e-12 || skew > skew_ns) {
      return Fail("invalid or stale calibrated gravity direction", error);
    }
  } else if (gravity != nullptr) {
    return Fail("gravity sample conflicts with already-aligned input", error);
  }
  std::vector<PointXYZI> points;
  points.reserve(cloud.point_size());
  for (const auto& point : cloud.point()) {
    if (!point.has_x() || !point.has_y() || !point.has_z() ||
        !point.has_intensity() || !std::isfinite(point.x()) ||
        !std::isfinite(point.y()) || !std::isfinite(point.z())) {
      return Fail("point cloud contains missing or non-finite fields", error);
    }
    const double intensity = point.intensity() * config_.intensity_scale();
    if (!std::isfinite(intensity) ||
        intensity > static_cast<double>(std::numeric_limits<float>::max())) {
      return Fail("scaled point intensity exceeds float limits", error);
    }
    points.push_back(
        {point.x(), point.y(), point.z(), static_cast<float>(intensity)});
  }
  GeometryPipelineResult geometry;
  const bool processed =
      config_.input_is_gravity_aligned()
          ? pipeline_.Process(points, &geometry, error)
          : pipeline_.ProcessWithEvidence(points, scan_time_ns, &gravity_sample,
                                          nullptr, &geometry, error);
  if (!processed) {
    // Patchwork++ may already have updated its adaptive state.
    const std::string process_error = error == nullptr ? "" : *error;
    std::string reset_error;
    initialized_ = pipeline_.Init(options_, &reset_error);
    return Fail("geometry processing failed; adaptive state reset: " +
                    process_error + (initialized_ ? "" : "; " + reset_error),
                error);
  }
  std::vector<PointXYZI> aligned;
  const std::vector<PointXYZI>* polar_points = &points;
  if (geometry.gravity_aligned) {
    const auto& q = geometry.rotation_wxyz;
    const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
    aligned.reserve(points.size());
    for (const auto& point : points) {
      const Eigen::Vector3d transformed =
          rotation * Eigen::Vector3d(point.x, point.y, point.z);
      aligned.push_back({static_cast<float>(transformed.x()),
                         static_cast<float>(transformed.y()),
                         static_cast<float>(transformed.z()), point.intensity});
    }
    polar_points = &aligned;
  }
  PolarBoundary polar;
  if (!ExtractPolarBoundary(*polar_points, geometry.ground.nonground_indices,
                            static_cast<float>(config_.polar_min_range_m()),
                            static_cast<float>(config_.polar_max_range_m()),
                            &polar, error)) {
    const std::string polar_error = error == nullptr ? "" : *error;
    std::string reset_error;
    initialized_ = pipeline_.Init(options_, &reset_error);
    return Fail("polar processing failed; adaptive state reset: " +
                    polar_error + (initialized_ ? "" : "; " + reset_error),
                error);
  }
  TraversabilityDiagnosticFrame output;
  *output.mutable_source_header() = cloud.header();
  output.set_sensor_frame(cloud.frame_id());
  output.set_measurement_time_sec(cloud.measurement_time());
  output.set_input_is_gravity_aligned(config_.input_is_gravity_aligned());
  output.set_point_count(static_cast<uint32_t>(points.size()));
  output.set_point_indices_included(config_.publish_point_indices());
  if (config_.publish_point_indices()) {
    for (uint32_t index : geometry.ground.ground_indices) {
      output.add_ground_point_index(index);
    }
    for (uint32_t index : geometry.ground.nonground_indices) {
      output.add_nonground_point_index(index);
    }
  }
  output.set_x_min_m(options_.surface.x_min);
  output.set_y_min_m(options_.surface.y_min);
  output.set_cell_size_m(options_.surface.cell_size);
  output.set_nx(static_cast<uint32_t>(geometry.surface.nx));
  output.set_ny(static_cast<uint32_t>(geometry.surface.ny));
  for (std::size_t id = 0; id < geometry.surface.cells.size(); ++id) {
    const auto& cell = geometry.surface.cells[id];
    const auto& terrain = geometry.traversability.cells[id];
    const bool ray_band_proxy =
        !geometry.ray_band_proxy.empty() && geometry.ray_band_proxy[id] != 0;
    if (!cell.has_elevation && terrain.risk_layers == 0 &&
        !terrain.risk_observed && !ray_band_proxy) {
      continue;
    }
    auto* entry = output.add_cells();
    entry->set_id(static_cast<uint32_t>(id));
    if (cell.has_elevation) {
      entry->set_elevation_z_m(cell.elevation_z);
    }
    entry->set_terrain_candidate(terrain.terrain_candidate);
    entry->set_risk_layers(terrain.risk_layers);
    entry->set_risk_observed(terrain.risk_observed);
    entry->set_risk_constrained_candidate(terrain.risk_constrained_candidate);
    if (geometry.ray_band_proxy_applied) {
      entry->set_ray_band_proxy(ray_band_proxy);
    }
  }
  output.set_polar_bin_count(static_cast<uint32_t>(polar.size()));
  output.set_polar_min_range_m(static_cast<float>(config_.polar_min_range_m()));
  output.set_polar_max_range_m(static_cast<float>(config_.polar_max_range_m()));
  output.set_sensor_height_m(config_.sensor_height_m());
  output.set_intensity_scale(config_.intensity_scale());
  output.set_surface_input_elapsed_ms(geometry.surface_input_elapsed_ms);
  output.set_surface_estimation_elapsed_ms(
      geometry.surface_estimation_elapsed_ms);
  output.set_risk_grid_elapsed_ms(geometry.risk_grid_elapsed_ms);
  output.set_classification_elapsed_ms(geometry.classification_elapsed_ms);
  output.set_geometry_frame(options_.surface.coordinate_frame);
  output.set_gravity_alignment_applied(geometry.gravity_aligned);
  for (double value : geometry.rotation_wxyz) {
    output.add_rotation_wxyz(value);
  }
  if (gravity != nullptr) {
    output.set_gravity_timestamp_sec(gravity->timestamp_sec());
    output.set_gravity_calibration_version(gravity->calibration_version());
  }
  for (std::size_t i = 0; i < polar.size(); ++i) {
    if (!polar[i].observed) {
      continue;
    }
    auto* hit = output.add_polar_hits();
    hit->set_bin(static_cast<uint32_t>(i));
    hit->set_distance_m(polar[i].distance);
    hit->set_source_point_index(polar[i].point_index);
  }
  output.set_curb_diagnostic_enabled(geometry.curb_diagnostic.has_value());
  output.set_coverage_available(false);
  output.set_ray_band_proxy_available(geometry.ray_band_proxy_applied);
  output.set_demoted_ground_points(
      static_cast<uint32_t>(geometry.demoted_ground_points));
  if (geometry.curb_diagnostic.has_value()) {
    const auto& curb = *geometry.curb_diagnostic;
    for (const auto& candidate : curb.candidates) {
      auto* entry = output.add_curb_candidates();
      entry->set_cell_id(static_cast<uint32_t>(candidate.cell_id));
      entry->set_x_m(candidate.x);
      entry->set_y_m(candidate.y);
      entry->set_z_m(candidate.z);
      entry->set_relative_height_m(candidate.height_m);
      entry->set_normal_x(candidate.normal_x);
      entry->set_normal_y(candidate.normal_y);
      entry->set_normal_z(candidate.normal_z);
      for (uint32_t index : candidate.point_indices) {
        entry->add_source_point_index(index);
      }
    }
    for (const auto& poly : curb.polylines) {
      auto* entry = output.add_curb_polylines();
      entry->set_length_m(poly.length_m);
      for (std::size_t idx : poly.candidate_indices) {
        entry->add_candidate_index(static_cast<uint32_t>(idx));
      }
      for (const auto& xy : poly.vertices_xy) {
        entry->add_x_m(xy[0]);
        entry->add_y_m(xy[1]);
      }
    }
    if (curb.positive_y.has_value()) {
      FillLine(*curb.positive_y, output.mutable_positive_y_line());
    }
    if (curb.negative_y.has_value()) {
      FillLine(*curb.negative_y, output.mutable_negative_y_line());
    }
  }
  output.set_pipeline_elapsed_ms(geometry.elapsed_ms);
  output.set_adapter_elapsed_ms(std::chrono::duration<double, std::milli>(
                                    std::chrono::steady_clock::now() - start)
                                    .count());
  *result = std::move(output);
  last_timestamp_ = cloud.measurement_time();
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

}  // namespace lidar_traversability
}  // namespace apollo
