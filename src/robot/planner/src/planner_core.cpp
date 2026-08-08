#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include "planner_core.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace robot
{

PlannerCore::PlannerCore(const rclcpp::Logger& logger)
: logger_(logger), occupancy_threshold_(50) {}

void PlannerCore::setOccupancyThreshold(int threshold) { occupancy_threshold_ = threshold; }

bool PlannerCore::worldToGrid(
  const nav_msgs::msg::OccupancyGrid & map, double x, double y, CellIndex & out) const
{
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  double res = map.info.resolution;

  int gx = static_cast<int>(std::floor((x - origin_x) / res));
  int gy = static_cast<int>(std::floor((y - origin_y) / res));

  if (gx < 0 || gx >= static_cast<int>(map.info.width) ||
      gy < 0 || gy >= static_cast<int>(map.info.height)) {
    return false;
  }

  out = CellIndex(gx, gy);
  return true;
}

geometry_msgs::msg::Point PlannerCore::gridToWorld(
  const nav_msgs::msg::OccupancyGrid & map, const CellIndex & idx) const
{
  geometry_msgs::msg::Point p;
  p.x = map.info.origin.position.x + (idx.x + 0.5) * map.info.resolution;
  p.y = map.info.origin.position.y + (idx.y + 0.5) * map.info.resolution;
  p.z = 0.0;
  return p;
}

bool PlannerCore::isFree(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & idx) const
{
  if (idx.x < 0 || idx.x >= static_cast<int>(map.info.width) ||
      idx.y < 0 || idx.y >= static_cast<int>(map.info.height)) {
    return false;
  }

  int8_t value = map.data[idx.y * static_cast<int>(map.info.width) + idx.x];
  if (value < 0) {
    // Unknown cells are treated as traversable but unconfirmed
    return true;
  }
  return value < occupancy_threshold_;
}

double PlannerCore::heuristic(const CellIndex & a, const CellIndex & b) const
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::optional<std::vector<CellIndex>> PlannerCore::planPath(
  const nav_msgs::msg::OccupancyGrid & map,
  const geometry_msgs::msg::Point & start_world,
  const geometry_msgs::msg::Point & goal_world) const
{
  CellIndex start, goal;
  if (!worldToGrid(map, start_world.x, start_world.y, start)) {
    RCLCPP_WARN(logger_, "Planner: start position is outside the map bounds");
    return std::nullopt;
  }
  if (!worldToGrid(map, goal_world.x, goal_world.y, goal)) {
    RCLCPP_WARN(logger_, "Planner: goal position is outside the map bounds");
    return std::nullopt;
  }

  if (!isFree(map, goal)) {
    RCLCPP_WARN(logger_, "Planner: goal cell is occupied");
    return std::nullopt;
  }

  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
  std::unordered_set<CellIndex, CellIndexHash> closed;

  g_score[start] = 0.0;
  open_set.emplace(start, heuristic(start, goal));

  static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  while (!open_set.empty()) {
    CellIndex current = open_set.top().index;
    open_set.pop();

    if (closed.count(current)) {
      continue;
    }

    if (current == goal) {
      std::vector<CellIndex> path;
      CellIndex node = current;
      path.push_back(node);
      while (came_from.count(node)) {
        node = came_from.at(node);
        path.push_back(node);
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    closed.insert(current);

    for (int i = 0; i < 8; ++i) {
      CellIndex neighbor(current.x + dx[i], current.y + dy[i]);
      // The start cell is always traversable, even if it falls inside
      // inflated space (e.g. the robot is sitting close to a wall) — we
      // only ever need to leave it, never be blocked from occupying it.
      bool neighbor_free = (neighbor == start) || isFree(map, neighbor);
      if (closed.count(neighbor) || !neighbor_free) {
        continue;
      }

      double step_cost = (dx[i] != 0 && dy[i] != 0) ? std::sqrt(2.0) : 1.0;
      double tentative_g = g_score[current] + step_cost;

      auto it = g_score.find(neighbor);
      if (it == g_score.end() || tentative_g < it->second) {
        g_score[neighbor] = tentative_g;
        came_from[neighbor] = current;
        open_set.emplace(neighbor, tentative_g + heuristic(neighbor, goal));
      }
    }
  }

  RCLCPP_WARN(logger_, "Planner: no path found to goal");
  return std::nullopt;
}

nav_msgs::msg::Path PlannerCore::toPathMsg(
  const std::vector<CellIndex> & cells,
  const nav_msgs::msg::OccupancyGrid & map,
  const std_msgs::msg::Header & header) const
{
  nav_msgs::msg::Path path;
  path.header = header;

  for (const auto & cell : cells) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = header;
    pose.pose.position = gridToWorld(map, cell);
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  return path;
}

}
