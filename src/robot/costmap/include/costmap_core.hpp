#ifndef COSTMAP_CORE_HPP_
#define COSTMAP_CORE_HPP_

#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

class CostmapCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    explicit CostmapCore(const rclcpp::Logger& logger);

    // Configuration
    void setResolution(double resolution);
    void setSize(int width, int height);
    void setInflationRadius(double inflation_radius);
    void setMaxCost(int max_cost);

    // Resets the grid to all-free, ready to accept a new scan
    void initializeCostmap();

    // Converts a polar (range, angle) laser reading into local grid indices,
    // with the robot/sensor at the center of the grid
    void convertToGrid(double range, double angle, int & x_grid, int & y_grid) const;

    // Marks a grid cell as occupied, if it falls within the grid bounds
    void markObstacle(int x_grid, int y_grid);

    // Inflates costs outward from occupied cells within inflation_radius_
    void inflateObstacles();

    // Packages the current grid into a publishable OccupancyGrid message
    nav_msgs::msg::OccupancyGrid getOccupancyGrid(const std_msgs::msg::Header & header) const;

  private:
    rclcpp::Logger logger_;

    double resolution_;
    int width_;
    int height_;
    double inflation_radius_;
    int8_t max_cost_;

    std::vector<int8_t> grid_;

    inline int index(int x, int y) const { return y * width_ + x; }
    bool inBounds(int x, int y) const;
};

}

#endif
