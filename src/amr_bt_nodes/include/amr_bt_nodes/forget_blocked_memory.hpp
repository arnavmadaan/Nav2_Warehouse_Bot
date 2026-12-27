#pragma once

#include <chrono>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"

namespace amr_bt_nodes
{

/// Asks the blocked-aisle memory layer to forget. SUCCESS once it has; FAILURE if the
/// layer isn't running or doesn't answer in time.
///
/// Not built on nav2_behavior_tree::BtServiceNode: that throws while the tree is loading
/// if the service is missing, so one tree couldn't serve both memory:=true and false.
class ForgetBlockedMemory : public BT::StatefulActionNode
{
public:
  ForgetBlockedMemory(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  using Empty = std_srvs::srv::Empty;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<Empty>::SharedPtr client_;
  rclcpp::Client<Empty>::SharedFuture answer_;
  int64_t request_id_ = 0;
  std::chrono::steady_clock::time_point deadline_;
};

}  // namespace amr_bt_nodes
