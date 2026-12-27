#pragma once

#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_bt_nodes
{

/// SUCCESS if the goal can never be reached: the walls and racks on the saved map, plus
/// the no-go zones, leave no route to it even with every temporary obstacle gone.
/// FAILURE otherwise, and also whenever it can't tell (no map yet, no robot position):
/// giving up on a goal needs evidence.
class GoalImpossible : public BT::ConditionNode
{
public:
  GoalImpossible(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_, zone_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_, zones_;
};

}  // namespace amr_bt_nodes
