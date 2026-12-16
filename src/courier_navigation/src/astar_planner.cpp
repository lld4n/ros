#include "courier_navigation/astar_planner.hpp"
#include <cmath>
#include <mutex>
#include <stdexcept>
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace courier_navigation
{
void AStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node || !costmap_ros) {throw std::runtime_error("A* requires a lifecycle node and costmap");}
  costmap_ros_ = costmap_ros;
  frame_ = costmap_ros->getGlobalFrameID();
  nav2_util::declare_parameter_if_not_declared(node, name + ".allow_unknown", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(node, name + ".cost_weight", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(node, name + ".max_planning_time", rclcpp::ParameterValue(1.0));
  node->get_parameter(name + ".allow_unknown", options_.allow_unknown);
  node->get_parameter(name + ".cost_weight", options_.cost_weight);
  node->get_parameter(name + ".max_planning_time", options_.max_time);
  if (!std::isfinite(options_.cost_weight) || options_.cost_weight < 0 ||
    !std::isfinite(options_.max_time) || options_.max_time <= 0)
  {throw std::invalid_argument("A* cost_weight must be nonnegative; max_planning_time must be positive");}
  RCLCPP_INFO(node->get_logger(), "Courier A* configured: 8 neighbors, no corner cutting, cost_weight=%.2f",
    options_.cost_weight);
}

void AStarPlanner::cleanup() {costmap_ros_.reset();}

nav_msgs::msg::Path AStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  const auto node = node_.lock();
  if (!node || !costmap_ros_) {throw nav2_core::PlannerException("A* is not configured");}
  if (start.header.frame_id != frame_ || goal.header.frame_id != frame_) {
    throw nav2_core::PlannerTFError("A* endpoints must be in " + frame_);
  }
  Grid grid;
  double resolution, ox, oy;
  unsigned sx, sy, gx, gy;
  {
    auto * map = costmap_ros_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    if (!std::isfinite(start.pose.position.x) || !std::isfinite(start.pose.position.y) ||
      !map->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy))
    {throw nav2_core::StartOutsideMapBounds("Start is outside the costmap");}
    if (!std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y) ||
      !map->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy))
    {throw nav2_core::GoalOutsideMapBounds("Goal is outside the costmap");}
    grid.width = map->getSizeInCellsX(); grid.height = map->getSizeInCellsY();
    resolution = map->getResolution(); ox = map->getOriginX(); oy = map->getOriginY();
    const auto * data = map->getCharMap();
    grid.costs.assign(data, data + static_cast<size_t>(grid.width) * grid.height);
  }  // Search a consistent snapshot without blocking sensor updates.
  const size_t first = static_cast<size_t>(sy) * grid.width + sx;
  const size_t last = static_cast<size_t>(gy) * grid.width + gx;
  if (!traversable(grid.costs[first], options_.allow_unknown)) {
    throw nav2_core::StartOccupied("Start cell is occupied or unknown");
  }
  if (!traversable(grid.costs[last], options_.allow_unknown)) {
    throw nav2_core::GoalOccupied("Goal cell is occupied or unknown");
  }
  const auto result = astar(grid, first, last, options_, cancel_checker);
  switch (result.status) {
    case SearchStatus::Canceled: throw nav2_core::PlannerCancelled("A* canceled");
    case SearchStatus::TimedOut: throw nav2_core::PlannerTimedOut("A* planning time exceeded");
    case SearchStatus::NoPath: throw nav2_core::NoValidPathCouldBeFound("A*: no traversable route to station");
    case SearchStatus::Success: break;
  }
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_;
  path.header.stamp = node->now();
  for (const size_t cell : result.cells) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = ox + (cell % grid.width + 0.5) * resolution;
    pose.pose.position.y = oy + (cell / grid.width + 0.5) * resolution;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  path.poses.front().pose = start.pose;
  if (path.poses.size() == 1) {path.poses.push_back(path.poses.front());}
  path.poses.back().pose = goal.pose;
  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & next = path.poses[i + 1].pose.position;
    auto & pose = path.poses[i].pose;
    const double yaw = std::atan2(next.y - pose.position.y, next.x - pose.position.x);
    pose.orientation.x = 0; pose.orientation.y = 0;
    pose.orientation.z = std::sin(yaw / 2); pose.orientation.w = std::cos(yaw / 2);
  }
  RCLCPP_DEBUG(node->get_logger(), "A*: expanded %zu cells, path %zu poses, cost %.3f m",
    result.expanded, path.poses.size(), result.cost * resolution);
  return path;
}
}  // namespace courier_navigation
PLUGINLIB_EXPORT_CLASS(courier_navigation::AStarPlanner, nav2_core::GlobalPlanner)
