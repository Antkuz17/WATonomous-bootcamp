#ifndef MAP_MEMORY_CORE_HPP_
#define MAP_MEMORY_CORE_HPP_

#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

class MapMemoryCore {
  public:
    explicit MapMemoryCore(const rclcpp::Logger& logger);

    // Allocates the global map, all cells starting unknown-free
    void initializeMap(double resolution, int width, int height, double origin_x, double origin_y);

    // Transforms an egocentric local costmap into the global frame using the
    // robot's pose and fuses it into the persistent global map
    void integrateCostmap(
      const nav_msgs::msg::OccupancyGrid & costmap,
      double robot_x, double robot_y, double robot_yaw);

    nav_msgs::msg::OccupancyGrid getGlobalMap(const std_msgs::msg::Header & header) const;

    bool isInitialized() const { return initialized_; }

  private:
    rclcpp::Logger logger_;

    bool initialized_;
    double resolution_;
    int width_;
    int height_;
    double origin_x_;
    double origin_y_;

    std::vector<int8_t> grid_;

    inline int index(int x, int y) const { return y * width_ + x; }
    bool worldToGrid(double x, double y, int & gx, int & gy) const;
};

}

#endif
