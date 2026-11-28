#ifndef MODULES_COSTMAP_COSTMAP_H_
#define MODULES_COSTMAP_COSTMAP_H_

#include <cstdint>
#include <vector>

namespace perception {

constexpr uint8_t NO_INFORMATION = 255;
constexpr uint8_t LETHAL_OBSTACLE = 254;
constexpr uint8_t INSCRIBED_INFLATED_OBSTACLE = 253;
constexpr uint8_t FREE_SPACE = 0;
constexpr uint8_t OBSERVATION_CLEAR = 1;
constexpr uint8_t OBSERVATION_HIT = 2;

struct Point3D {
  float x, y, z;
};

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct SensorOrigin2D {
  double x = 0.0;
  double y = 0.0;
};

// A caller-validated free-space observation, with angle in base axes and range
// measured from the sensor origin.
struct ClearingRay {
  double angle;
  double range;
};

struct CostmapConfig {
  double resolution = 0.05;
  int size_x = 200;
  int size_y = 200;
  float min_obstacle_height = 0.08f;
  float max_obstacle_height = 1.50f;
  double obstacle_max_range = 6.0;
  double raytrace_max_range = 8.0;
  int angle_bins = 720;
  uint8_t hit_weight = 35;
  uint8_t miss_weight = 15;
  uint8_t occupied_threshold = 70;
  uint8_t free_threshold = 30;
  double inscribed_radius = 0.25;
  double inflation_radius = 0.65;
  double cost_scaling_factor = 5.0;
};

class LiteCostmap2D {
 public:
  explicit LiteCostmap2D(const CostmapConfig& config);
  void reset();

  // Cloud, sensor origin and ray angles are in base; pose is in continuous
  // ODOM. Empty input conveys no observation. A hit wins over clearing.
  void update(const Pose2D& robot_odom,
              const std::vector<Point3D>& cloud_in_base,
              const std::vector<ClearingRay>& clearing_rays = {},
              const SensorOrigin2D& sensor_in_base = {});

  bool worldToMap(double wx, double wy, int& mx, int& my) const;
  void mapToWorld(int mx, int my, double& wx, double& wy) const;
  uint8_t getCost(int mx, int my) const;
  const std::vector<uint8_t>& getMasterGrid() const { return master_costmap_; }
  const std::vector<uint8_t>& getInflationGrid() const {
    return inflation_costmap_;
  }
  const std::vector<uint8_t>& getOccupancyScores() const {
    return log_odds_grid_;
  }
  const std::vector<uint8_t>& getObservations() const { return observations_; }
  const CostmapConfig& getConfig() const { return cfg_; }
  double getOriginX() const { return origin_x_; }
  double getOriginY() const { return origin_y_; }

 private:
  struct VirtualRay {
    double range;
    double angle;
    bool hit;
  };
  struct InflationOffset {
    int dx, dy;
    uint8_t cost;
  };
  enum class Endpoint { kClear, kMark, kExclude };

  void precomputeInflationLUT();
  void updateOrigin(double x, double y, double sensor_x, double sensor_y);
  void compressPointCloudToVirtualScan(
      const std::vector<Point3D>& cloud,
      const std::vector<ClearingRay>& clearing_rays,
      const SensorOrigin2D& sensor_in_base);
  void raytraceAndMarkObstacles(const Pose2D& pose, double sensor_x,
                                double sensor_y);
  void clipRayToMapBounds(double x0, double y0, double& x1, double& y1,
                          bool& hit) const;
  void bresenhamRaytraceClear(int x0, int y0, int x1, int y1,
                              Endpoint endpoint);
  void clearRobotFootprint(const Pose2D& pose, bool clear_scores);
  void inflateCostmap();

  CostmapConfig cfg_;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  std::vector<uint8_t> log_odds_grid_;
  std::vector<uint8_t> master_costmap_;
  std::vector<uint8_t> inflation_costmap_;
  std::vector<uint8_t> observations_;
  std::vector<VirtualRay> virtual_scan_;
  std::vector<InflationOffset> inflation_lut_;
};

}  // namespace perception

#endif  // MODULES_COSTMAP_COSTMAP_H_
