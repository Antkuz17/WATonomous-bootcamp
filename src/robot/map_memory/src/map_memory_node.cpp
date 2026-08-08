#include <chrono>
#include <cmath>

#include "map_memory_node.hpp"

MapMemoryNode::MapMemoryNode()
: Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger())),
  costmap_received_(false), robot_x_(0.0), robot_y_(0.0), robot_yaw_(0.0),
  last_update_x_(0.0), last_update_y_(0.0), has_pose_(false), should_update_map_(false)
{
  double resolution = this->declare_parameter<double>("resolution", 0.1);
  int width = this->declare_parameter<int>("width", 300);
  int height = this->declare_parameter<int>("height", 300);
  update_distance_threshold_ = this->declare_parameter<double>("update_distance_threshold", 1.5);
  double update_period = this->declare_parameter<double>("update_period", 1.0);

  double origin_x = -(width * resolution) / 2.0;
  double origin_y = -(height * resolution) / 2.0;
  map_memory_.initializeMap(resolution, width, height, origin_x, origin_y);

  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(update_period), std::bind(&MapMemoryNode::updateMap, this));

  // Publish an initial (empty) map immediately so downstream nodes have
  // something to plan against before the robot has moved at all
  updateMap();
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_costmap_ = *msg;
  costmap_received_ = true;
}

double MapMemoryNode::extractYaw(const geometry_msgs::msg::Quaternion & q)
{
  double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_x_ = msg->pose.pose.position.x;
  robot_y_ = msg->pose.pose.position.y;
  robot_yaw_ = extractYaw(msg->pose.pose.orientation);

  if (!has_pose_) {
    last_update_x_ = robot_x_;
    last_update_y_ = robot_y_;
    has_pose_ = true;
    return;
  }

  double distance = std::hypot(robot_x_ - last_update_x_, robot_y_ - last_update_y_);
  if (distance >= update_distance_threshold_) {
    should_update_map_ = true;
    last_update_x_ = robot_x_;
    last_update_y_ = robot_y_;
  }
}

void MapMemoryNode::updateMap()
{
  if (costmap_received_ && should_update_map_) {
    map_memory_.integrateCostmap(latest_costmap_, robot_x_, robot_y_, robot_yaw_);
    should_update_map_ = false;
  }

  std_msgs::msg::Header header;
  header.stamp = this->now();
  header.frame_id = "sim_world";

  map_pub_->publish(map_memory_.getGlobalMap(header));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
