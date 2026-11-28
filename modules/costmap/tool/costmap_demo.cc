#include <iostream>
#include <string>
#include <vector>

#include "modules/costmap/costmap.h"

namespace {

void printCostmap(const perception::LiteCostmap2D& map,
                  const perception::Pose2D& pose) {
  const auto& cfg = map.getConfig();
  int rx = -1;
  int ry = -1;
  map.worldToMap(pose.x, pose.y, rx, ry);
  std::cout << "\n[R]=robot [#]=obstacle [@]=inscribed [+.]=inflated "
               "[ ]=free [?]=unknown\n";
  std::cout << "+" << std::string(cfg.size_x, '-') << "+\n";
  for (int y = cfg.size_y - 1; y >= 0; --y) {
    std::cout << "|";
    for (int x = 0; x < cfg.size_x; ++x) {
      const auto cost = map.getCost(x, y);
      char value = ' ';
      if (x == rx && y == ry)
        value = 'R';
      else if (cost == perception::NO_INFORMATION)
        value = '?';
      else if (cost == perception::LETHAL_OBSTACLE)
        value = '#';
      else if (cost == perception::INSCRIBED_INFLATED_OBSTACLE)
        value = '@';
      else if (cost >= 120)
        value = '+';
      else if (cost > 0)
        value = '.';
      std::cout << value;
    }
    std::cout << "|\n";
  }
  std::cout << "+" << std::string(cfg.size_x, '-') << "+\n";
}

std::vector<perception::Point3D> simulatedCloud(const perception::Pose2D& pose,
                                                bool pedestrian) {
  std::vector<perception::Point3D> cloud;
  for (float y = -1.2f; y <= 1.2f; y += 0.03f) {
    cloud.push_back({static_cast<float>(2.0 - pose.x),
                     static_cast<float>(y - pose.y), 0.4f});
  }
  if (pedestrian) {
    for (float y = -0.1f; y <= 0.2f; y += 0.03f) {
      cloud.push_back({static_cast<float>(1.0 - pose.x),
                       static_cast<float>(y - pose.y), 0.5f});
    }
  }
  return cloud;
}

}  // namespace

int main() {
  perception::CostmapConfig cfg;
  cfg.resolution = 0.1;
  cfg.size_x = 60;
  cfg.size_y = 30;
  cfg.inscribed_radius = 0.2;
  cfg.inflation_radius = 0.55;
  cfg.angle_bins = 360;
  perception::LiteCostmap2D map(cfg);
  perception::Pose2D pose;
  for (int i = 0; i < 2; ++i) map.update(pose, simulatedCloud(pose, true));
  std::cout << "Step 1: pedestrian present";
  printCostmap(map, pose);
  pose.x = 0.4;
  for (int i = 0; i < 3; ++i) map.update(pose, simulatedCloud(pose, false));
  std::cout << "Step 2: pedestrian left, robot moved";
  printCostmap(map, pose);
}
