#include "amr_bt_nodes/forget_blocked_memory.hpp"

#include <memory>

namespace amr_bt_nodes
{

ForgetBlockedMemory::ForgetBlockedMemory(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(group_, node_->get_node_base_interface());
  std::string service = "/global_costmap/blocked_aisle_layer/forget";
  getInput("service_name", service);
  client_ = node_->create_client<Empty>(service, rclcpp::ServicesQoS(), group_);
}

BT::PortsList ForgetBlockedMemory::providedPorts()
{
  return {
    BT::InputPort<std::string>(
      "service_name", "/global_costmap/blocked_aisle_layer/forget", "The layer's forget service"),
    BT::InputPort<int>("timeout_ms", 2000, "How long to wait for its answer")};
}

BT::NodeStatus ForgetBlockedMemory::onStart()
{
  if (!client_->service_is_ready()) {
    RCLCPP_DEBUG(node_->get_logger(), "ForgetBlockedMemory: the memory layer isn't running");
    return BT::NodeStatus::FAILURE;
  }
  int timeout_ms = 2000;
  getInput("timeout_ms", timeout_ms);
  deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  auto sent = client_->async_send_request(std::make_shared<Empty::Request>());
  request_id_ = sent.request_id;
  answer_ = sent.future.share();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ForgetBlockedMemory::onRunning()
{
  executor_.spin_some();
  if (answer_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    RCLCPP_INFO(node_->get_logger(), "ForgetBlockedMemory: remembered blockages forgotten");
    return BT::NodeStatus::SUCCESS;
  }
  if (std::chrono::steady_clock::now() > deadline_) {
    RCLCPP_WARN(node_->get_logger(), "ForgetBlockedMemory: no answer from the memory layer");
    onHalted();
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void ForgetBlockedMemory::onHalted()
{
  client_->remove_pending_request(request_id_);
}

}  // namespace amr_bt_nodes
