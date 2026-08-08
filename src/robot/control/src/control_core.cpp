#include <algorithm>
#include <cmath>

#include "control_core.hpp"

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger)
: logger_(logger), lookahead_distance_(1.0), linear_speed_(0.5),
  goal_tolerance_(0.2), max_angular_speed_(1.5) {}

void ControlCore::setLookaheadDistance(double distance) { lookahead_distance_ = distance; }
void ControlCore::setLinearSpeed(double speed) { linear_speed_ = speed; }
void ControlCore::setGoalTolerance(double tolerance) { goal_tolerance_ = tolerance; }
void ControlCore::setMaxAngularSpeed(double speed) { max_angular_speed_ = speed; }

double ControlCore::computeDistance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double ControlCore::extractYaw(const geometry_msgs::msg::Quaternion & q)
{
  double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

bool ControlCore::isGoalReached(const nav_msgs::msg::Path & path, const geometry_msgs::msg::Pose & robot_pose) const
{
  if (path.poses.empty()) {
    return true;
  }
  return computeDistance(path.poses.back().pose.position, robot_pose.position) < goal_tolerance_;
}

std::optional<geometry_msgs::msg::PoseStamped> ControlCore::findLookaheadPoint(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Pose & robot_pose) const
{
  if (path.poses.empty()) {
    return std::nullopt;
  }

  for (const auto & pose_stamped : path.poses) {
    if (computeDistance(pose_stamped.pose.position, robot_pose.position) >= lookahead_distance_) {
      return pose_stamped;
    }
  }

  // Whole path is closer than the lookahead distance; head straight for the end
  return path.poses.back();
}

geometry_msgs::msg::Twist ControlCore::computeVelocity(
  const geometry_msgs::msg::PoseStamped & target, const geometry_msgs::msg::Pose & robot_pose) const
{
  geometry_msgs::msg::Twist cmd_vel;

  double yaw = extractYaw(robot_pose.orientation);

  double dx = target.pose.position.x - robot_pose.position.x;
  double dy = target.pose.position.y - robot_pose.position.y;

  // Rotate the target into the robot's local frame (x forward, y left)
  double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
  double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;

  double lookahead_sq = local_x * local_x + local_y * local_y;
  if (lookahead_sq < 1e-6) {
    return cmd_vel;
  }

  // Curvature of the arc from the robot to the lookahead point
  double curvature = 2.0 * local_y / lookahead_sq;

  cmd_vel.linear.x = linear_speed_;
  cmd_vel.angular.z = std::clamp(curvature * linear_speed_, -max_angular_speed_, max_angular_speed_);

  return cmd_vel;
}

}
