#include <chrono>
#include <cmath>

#include "planner_node.hpp"

PlannerNode::PlannerNode()
: Node("planner"), planner_(robot::PlannerCore(this->get_logger())),
  state_(State::WAITING_FOR_GOAL), map_received_(false), goal_received_(false),
  plan_started_at_(this->now())
{
  goal_tolerance_ = this->declare_parameter<double>("goal_tolerance", 0.5);
  replan_timeout_ = this->declare_parameter<double>("replan_timeout", 5.0);
  int occupancy_threshold = this->declare_parameter<int>("occupancy_threshold", 50);
  planner_.setOccupancyThreshold(occupancy_threshold);

  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  current_map_ = *msg;
  map_received_ = true;

  // The map changed underneath us; replan against the fresher data
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    planPath();
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  goal_ = *msg;
  goal_received_ = true;
  state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
  RCLCPP_INFO(this->get_logger(), "New goal received: (%.2f, %.2f)", goal_.point.x, goal_.point.y);
  planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_odom_ = msg;
}

bool PlannerNode::goalReached() const
{
  if (!robot_odom_) {
    return false;
  }
  double dx = goal_.point.x - robot_odom_->pose.pose.position.x;
  double dy = goal_.point.y - robot_odom_->pose.pose.position.y;
  return std::hypot(dx, dy) < goal_tolerance_;
}

void PlannerNode::timerCallback()
{
  if (state_ != State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    return;
  }

  if (goalReached()) {
    RCLCPP_INFO(this->get_logger(), "Goal reached!");
    state_ = State::WAITING_FOR_GOAL;
    return;
  }

  double elapsed = (this->now() - plan_started_at_).seconds();
  if (elapsed >= replan_timeout_) {
    RCLCPP_INFO(this->get_logger(), "Replanning due to timeout...");
    planPath();
  }
}

void PlannerNode::planPath()
{
  if (!goal_received_ || !map_received_ || !robot_odom_) {
    RCLCPP_WARN(this->get_logger(), "Cannot plan path: missing map, goal, or odometry");
    return;
  }

  auto path_cells = planner_.planPath(current_map_, robot_odom_->pose.pose.position, goal_.point);
  plan_started_at_ = this->now();

  if (!path_cells) {
    RCLCPP_WARN(this->get_logger(), "Failed to find a path to the goal");
    return;
  }

  std_msgs::msg::Header header;
  header.stamp = this->now();
  header.frame_id = current_map_.header.frame_id;

  path_pub_->publish(planner_.toPathMsg(*path_cells, current_map_, header));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
