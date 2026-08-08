#ifndef PLANNER_CORE_HPP_
#define PLANNER_CORE_HPP_

#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace robot
{

// ------------------- Supporting Structures -------------------

// 2D grid index
struct CellIndex
{
  int x;
  int y;

  CellIndex(int xx, int yy) : x(xx), y(yy) {}
  CellIndex() : x(0), y(0) {}

  bool operator==(const CellIndex &other) const
  {
    return (x == other.x && y == other.y);
  }

  bool operator!=(const CellIndex &other) const
  {
    return (x != other.x || y != other.y);
  }
};

// Hash function for CellIndex so it can be used in std::unordered_map
struct CellIndexHash
{
  std::size_t operator()(const CellIndex &idx) const
  {
    return std::hash<int>()(idx.x) ^ (std::hash<int>()(idx.y) << 1);
  }
};

// Structure representing a node in the A* open set
struct AStarNode
{
  CellIndex index;
  double f_score;  // f = g + h

  AStarNode(CellIndex idx, double f) : index(idx), f_score(f) {}
};

// Comparator for the priority queue (min-heap by f_score)
struct CompareF
{
  bool operator()(const AStarNode &a, const AStarNode &b)
  {
    return a.f_score > b.f_score;
  }
};

class PlannerCore {
  public:
    explicit PlannerCore(const rclcpp::Logger& logger);

    void setOccupancyThreshold(int threshold);

    // Runs A* from start_world to goal_world on the given occupancy grid.
    // Returns std::nullopt if either point is off the map or no path exists.
    std::optional<std::vector<CellIndex>> planPath(
      const nav_msgs::msg::OccupancyGrid & map,
      const geometry_msgs::msg::Point & start_world,
      const geometry_msgs::msg::Point & goal_world) const;

    nav_msgs::msg::Path toPathMsg(
      const std::vector<CellIndex> & cells,
      const nav_msgs::msg::OccupancyGrid & map,
      const std_msgs::msg::Header & header) const;

  private:
    rclcpp::Logger logger_;
    int occupancy_threshold_;

    bool worldToGrid(const nav_msgs::msg::OccupancyGrid & map, double x, double y, CellIndex & out) const;
    geometry_msgs::msg::Point gridToWorld(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & idx) const;
    bool isFree(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & idx) const;
    double heuristic(const CellIndex & a, const CellIndex & b) const;
};

}

#endif
