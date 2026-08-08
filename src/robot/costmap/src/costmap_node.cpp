#include <cmath>

#include "costmap_node.hpp"

CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
  double resolution = this->declare_parameter<double>("resolution", 0.3);
  int width = this->declare_parameter<int>("width", 40);
  int height = this->declare_parameter<int>("height", 40);
  double inflation_radius = this->declare_parameter<double>("inflation_radius", 1.0);
  int max_cost = this->declare_parameter<int>("max_cost", 100);

  costmap_.setResolution(resolution);
  costmap_.setSize(width, height);
  costmap_.setInflationRadius(inflation_radius);
  costmap_.setMaxCost(max_cost);

  laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar", 10, std::bind(&CostmapNode::laserCallback, this, std::placeholders::_1));

  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
  costmap_.initializeCostmap();

  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    double range = msg->ranges[i];
    if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) {
      continue;
    }

    double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;

    int x_grid, y_grid;
    costmap_.convertToGrid(range, angle, x_grid, y_grid);
    costmap_.markObstacle(x_grid, y_grid);
  }

  costmap_.inflateObstacles();

  costmap_pub_->publish(costmap_.getOccupancyGrid(msg->header));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}
