#ifndef COURIER_NAVIGATION__ASTAR_PLANNER_HPP_
#define COURIER_NAVIGATION__ASTAR_PLANNER_HPP_
#include <memory>
#include <string>
#include "nav2_core/global_planner.hpp"
#include "courier_navigation/astar.hpp"

namespace courier_navigation
{
class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override {}
  void deactivate() override {}
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal, std::function<bool()> cancel_checker) override;
private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string frame_;
  SearchOptions options_;
};
}  // namespace courier_navigation
#endif
