#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

namespace robot
{

class ControlCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    explicit ControlCore(const rclcpp::Logger& logger);

    void setLookaheadDistance(double distance);
    void setLinearSpeed(double speed);
    void setGoalTolerance(double tolerance);
    void setMaxAngularSpeed(double speed);

    // True once the robot is within goal_tolerance_ of the final path pose
    bool isGoalReached(const nav_msgs::msg::Path & path, const geometry_msgs::msg::Pose & robot_pose) const;

    // First path pose at least lookahead_distance_ away from the robot,
    // falling back to the final pose if the whole path is closer than that
    std::optional<geometry_msgs::msg::PoseStamped> findLookaheadPoint(
      const nav_msgs::msg::Path & path, const geometry_msgs::msg::Pose & robot_pose) const;

    // Pure Pursuit: steers along the arc connecting the robot to the target
    geometry_msgs::msg::Twist computeVelocity(
      const geometry_msgs::msg::PoseStamped & target, const geometry_msgs::msg::Pose & robot_pose) const;

    static double computeDistance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b);
    static double extractYaw(const geometry_msgs::msg::Quaternion & quat);

  private:
    rclcpp::Logger logger_;

    double lookahead_distance_;
    double linear_speed_;
    double goal_tolerance_;
    double max_angular_speed_;
};

}

#endif
