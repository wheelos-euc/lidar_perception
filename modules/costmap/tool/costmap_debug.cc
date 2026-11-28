#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "modules/costmap/costmap.h"

namespace {

void writeGrid(const std::vector<uint8_t>& grid) {
  std::cout << '[';
  for (size_t i = 0; i < grid.size(); ++i) {
    if (i) std::cout << ',';
    std::cout << static_cast<int>(grid[i]);
  }
  std::cout << ']';
}

int run(const std::string& mode, perception::CostmapConfig cfg,
        const perception::SensorOrigin2D& sensor) {
  if (mode != "static-sensor" && mode != "odom-base") {
    throw std::invalid_argument("mode must be static-sensor or odom-base");
  }
  perception::LiteCostmap2D map(cfg);
  std::cout << std::setprecision(17) << "{\"version\":2,\"mode\":\"" << mode
            << "\",\"resolution\":" << cfg.resolution
            << ",\"size_x\":" << cfg.size_x << ",\"size_y\":" << cfg.size_y
            << ",\"inscribed_radius\":" << cfg.inscribed_radius
            << ",\"inflation_radius\":" << cfg.inflation_radius
            << ",\"obstacle_max_range\":" << cfg.obstacle_max_range
            << ",\"raytrace_max_range\":" << cfg.raytrace_max_range
            << ",\"cost_scaling_factor\":" << cfg.cost_scaling_factor
            << ",\"sensor_origin\":[" << sensor.x << ',' << sensor.y << ']'
            << ",\"min_height\":" << cfg.min_obstacle_height
            << ",\"max_height\":" << cfg.max_obstacle_height << ",\"frames\":[";
  std::string token;
  uint64_t previous_time = 0;
  size_t frames = 0;
  while (std::cin >> token) {
    if (token != "FRAME") throw std::runtime_error("expected FRAME");
    uint64_t time;
    perception::Pose2D pose;
    size_t count;
    if (!(std::cin >> time >> pose.x >> pose.y >> pose.yaw >> count)) {
      throw std::runtime_error("invalid frame header");
    }
    if (count > 10000000) throw std::runtime_error("frame exceeds point limit");
    if (frames && time <= previous_time) {
      throw std::runtime_error("frame times must increase");
    }
    if (mode == "static-sensor" &&
        (pose.x != 0.0 || pose.y != 0.0 || pose.yaw != 0.0)) {
      throw std::runtime_error("static-sensor pose must be zero");
    }
    std::vector<perception::Point3D> points;
    points.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      perception::Point3D point;
      if (!(std::cin >> point.x >> point.y >> point.z) ||
          !std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z)) {
        throw std::runtime_error("invalid point");
      }
      points.push_back(point);
    }
    if (mode == "static-sensor" && frames) map.reset();
    map.update(pose, points, {}, sensor);
    if (frames) std::cout << ',';
    std::cout << "{\"time_ns\":\"" << time << "\",\"pose\":[" << pose.x << ','
              << pose.y << ',' << pose.yaw << "],\"origin\":["
              << map.getOriginX() << ',' << map.getOriginY()
              << "],\"point_count\":" << count << ",\"cost\":";
    writeGrid(map.getMasterGrid());
    std::cout << ",\"inflation\":";
    writeGrid(map.getInflationGrid());
    std::cout << ",\"score\":";
    writeGrid(map.getOccupancyScores());
    std::cout << ",\"observations\":";
    writeGrid(map.getObservations());
    std::cout << ",\"points\":[";
    const size_t stride = std::max<size_t>(1, (points.size() + 4999) / 5000);
    bool first = true;
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    for (size_t i = 0; i < points.size(); i += stride) {
      const auto& p = points[i];
      if (!first) std::cout << ',';
      first = false;
      std::cout << '[' << pose.x + c * p.x - s * p.y << ','
                << pose.y + s * p.x + c * p.y << ',' << p.z << ']';
    }
    std::cout << "]}";
    previous_time = time;
    ++frames;
  }
  if (!std::cin.eof()) throw std::runtime_error("input read failed");
  if (!frames) throw std::runtime_error("no frames");
  std::cout << "]}\n";
  if (!std::cout) throw std::runtime_error("output write failed");
  std::cerr << "Exported " << frames << " frames\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc % 2 != 0) {
      throw std::invalid_argument(
          "usage: costmap_debug <static-sensor|odom-base> [option value ...]");
    }
    const std::string mode = argv[1];
    perception::CostmapConfig cfg;
    perception::SensorOrigin2D sensor;
    if (mode == "static-sensor") cfg.inscribed_radius = 0.0;
    for (int i = 2; i < argc; i += 2) {
      const std::string option = argv[i];
      size_t consumed = 0;
      const double value = std::stod(argv[i + 1], &consumed);
      if (consumed != std::string(argv[i + 1]).size()) {
        throw std::invalid_argument("invalid option value");
      }
      if (option == "--resolution")
        cfg.resolution = value;
      else if (option == "--min-height")
        cfg.min_obstacle_height = value;
      else if (option == "--max-height")
        cfg.max_obstacle_height = value;
      else if (option == "--inflation-radius")
        cfg.inflation_radius = value;
      else if (option == "--inscribed-radius" && mode == "odom-base") {
        cfg.inscribed_radius = value;
      } else if (option == "--sensor-x" && mode == "odom-base") {
        sensor.x = value;
      } else if (option == "--sensor-y" && mode == "odom-base") {
        sensor.y = value;
      } else {
        throw std::invalid_argument("unknown or incompatible option: " +
                                    option);
      }
    }
    return run(mode, cfg, sensor);
  } catch (const std::exception& e) {
    std::cerr << "costmap_debug: " << e.what() << '\n';
    return 1;
  }
}
