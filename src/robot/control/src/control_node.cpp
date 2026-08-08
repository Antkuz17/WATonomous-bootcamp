#include <chrono>

#include "control_node.hpp"

ControlNode::ControlNode() : Node("control"), control_(robot::ControlCore(this->get_logger())) {
  double lookahead_distance = this->declare_parameter<double>("lookahead_distance", 1.0);
  double linear_speed = this->declare_parameter<double>("linear_speed", 0.5);
  double goal_tolerance = this->declare_parameter<double>("goal_tolerance", 0.2);
  double max_angular_speed = this->declare_parameter<double>("max_angular_speed", 1.5);

  control_.setLookaheadDistance(lookahead_distance);
  control_.setLinearSpeed(linear_speed);
  control_.setGoalTolerance(goal_tolerance);
  control_.setMaxAngularSpeed(max_angular_speed);

  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 10, std::bind(&ControlNode::pathCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&ControlNode::odomCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&ControlNode::controlLoop, this));
}

void ControlNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
  current_path_ = msg;
}

void ControlNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_odom_ = msg;
}

void ControlNode::controlLoop() {
  if (!current_path_ || !robot_odom_ || current_path_->poses.empty()) {
    return;
  }

  if (control_.isGoalReached(*current_path_, robot_odom_->pose.pose)) {
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return;
  }

  auto lookahead_point = control_.findLookaheadPoint(*current_path_, robot_odom_->pose.pose);
  if (!lookahead_point) {
    return;
  }

  cmd_vel_pub_->publish(control_.computeVelocity(*lookahead_point, robot_odom_->pose.pose));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
