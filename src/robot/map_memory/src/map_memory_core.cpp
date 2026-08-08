#include <algorithm>
#include <cmath>

#include "map_memory_core.hpp"

namespace robot
{

MapMemoryCore::MapMemoryCore(const rclcpp::Logger& logger)
: logger_(logger), initialized_(false), resolution_(0.1), width_(0), height_(0),
  origin_x_(0.0), origin_y_(0.0) {}

void MapMemoryCore::initializeMap(double resolution, int width, int height, double origin_x, double origin_y)
{
  resolution_ = resolution;
  width_ = width;
  height_ = height;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  grid_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0);
  initialized_ = true;
}

bool MapMemoryCore::worldToGrid(double x, double y, int & gx, int & gy) const
{
  gx = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  gy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
  return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
}

void MapMemoryCore::integrateCostmap(
  const nav_msgs::msg::OccupancyGrid & costmap,
  double robot_x, double robot_y, double robot_yaw)
{
  if (!initialized_ || costmap.data.empty()) {
    return;
  }

  double local_res = costmap.info.resolution;
  int local_w = static_cast<int>(costmap.info.width);
  int local_h = static_cast<int>(costmap.info.height);
  double local_origin_x = costmap.info.origin.position.x;
  double local_origin_y = costmap.info.origin.position.y;

  double cos_yaw = std::cos(robot_yaw);
  double sin_yaw = std::sin(robot_yaw);

  // The local costmap is coarser than the global map, so each local cell must
  // be splatted across a block of global cells to avoid leaving holes
  int block = std::max(1, static_cast<int>(std::round(local_res / resolution_)));

  for (int ly = 0; ly < local_h; ++ly) {
    for (int lx = 0; lx < local_w; ++lx) {
      int8_t value = costmap.data[ly * local_w + lx];
      if (value <= 0) {
        continue;
      }

      double local_x = local_origin_x + (lx + 0.5) * local_res;
      double local_y = local_origin_y + (ly + 0.5) * local_res;

      double global_x = robot_x + cos_yaw * local_x - sin_yaw * local_y;
      double global_y = robot_y + sin_yaw * local_x + cos_yaw * local_y;

      int gx, gy;
      if (!worldToGrid(global_x, global_y, gx, gy)) {
        continue;
      }

      int half = block / 2;
      for (int dy = -half; dy <= half; ++dy) {
        for (int dx = -half; dx <= half; ++dx) {
          int nx = gx + dx;
          int ny = gy + dy;
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {
            continue;
          }
          int8_t & cell = grid_[index(nx, ny)];
          if (value > cell) {
            cell = value;
          }
        }
      }
    }
  }
}

nav_msgs::msg::OccupancyGrid MapMemoryCore::getGlobalMap(const std_msgs::msg::Header & header) const
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.header = header;

  msg.info.resolution = static_cast<float>(resolution_);
  msg.info.width = static_cast<uint32_t>(width_);
  msg.info.height = static_cast<uint32_t>(height_);
  msg.info.origin.position.x = origin_x_;
  msg.info.origin.position.y = origin_y_;
  msg.info.origin.orientation.w = 1.0;

  msg.data.assign(grid_.begin(), grid_.end());
  return msg;
}

}
