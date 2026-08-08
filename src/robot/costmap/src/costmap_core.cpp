#include <algorithm>
#include <cmath>

#include "costmap_core.hpp"

namespace robot
{

CostmapCore::CostmapCore(const rclcpp::Logger& logger)
: logger_(logger), resolution_(0.3), width_(40), height_(40),
  inflation_radius_(1.0), max_cost_(100)
{
  initializeCostmap();
}

void CostmapCore::setResolution(double resolution) { resolution_ = resolution; }

void CostmapCore::setSize(int width, int height) { width_ = width; height_ = height; }

void CostmapCore::setInflationRadius(double inflation_radius) { inflation_radius_ = inflation_radius; }

void CostmapCore::setMaxCost(int max_cost) { max_cost_ = static_cast<int8_t>(max_cost); }

bool CostmapCore::inBounds(int x, int y) const
{
  return x >= 0 && x < width_ && y >= 0 && y < height_;
}

void CostmapCore::initializeCostmap()
{
  grid_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0);
}

bool CostmapCore::isValidRange(double range, double sensor_range_min, double sensor_range_max) const
{
  double min_range = std::max(sensor_range_min, kMinObstacleRange);
  return std::isfinite(range) && range >= min_range && range <= sensor_range_max;
}

void CostmapCore::convertToGrid(double range, double angle, int & x_grid, int & y_grid) const
{
  // Obstacle position relative to the sensor, in metres
  double x = range * std::cos(angle);
  double y = range * std::sin(angle);

  // The sensor sits at the center of the local grid
  x_grid = static_cast<int>(std::floor(x / resolution_)) + width_ / 2;
  y_grid = static_cast<int>(std::floor(y / resolution_)) + height_ / 2;
}

void CostmapCore::markObstacle(int x_grid, int y_grid)
{
  if (inBounds(x_grid, y_grid)) {
    grid_[index(x_grid, y_grid)] = max_cost_;
  }
}

void CostmapCore::inflateObstacles()
{
  std::vector<int8_t> inflated = grid_;
  int radius_cells = static_cast<int>(std::ceil(inflation_radius_ / resolution_));

  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (grid_[index(x, y)] != max_cost_) {
        continue;
      }

      for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
          int nx = x + dx;
          int ny = y + dy;
          if (!inBounds(nx, ny)) {
            continue;
          }

          double distance = std::hypot(dx, dy) * resolution_;
          if (distance > inflation_radius_) {
            continue;
          }

          int8_t cost = static_cast<int8_t>(
            std::lround(max_cost_ * (1.0 - distance / inflation_radius_)));

          if (cost > inflated[index(nx, ny)]) {
            inflated[index(nx, ny)] = cost;
          }
        }
      }
    }
  }

  grid_ = std::move(inflated);
}

nav_msgs::msg::OccupancyGrid CostmapCore::getOccupancyGrid(const std_msgs::msg::Header & header) const
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.header = header;

  msg.info.resolution = static_cast<float>(resolution_);
  msg.info.width = static_cast<uint32_t>(width_);
  msg.info.height = static_cast<uint32_t>(height_);

  // Grid is centered on the sensor/robot
  msg.info.origin.position.x = -(width_ * resolution_) / 2.0;
  msg.info.origin.position.y = -(height_ * resolution_) / 2.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data.assign(grid_.begin(), grid_.end());
  return msg;
}

}
