#include "amr_bt_nodes/goal_impossible.hpp"

#include <chrono>
#include <cmath>
#include <memory>

#include "amr_bt_nodes/route_search.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/robot_utils.hpp"
#include "tf2_ros/buffer.h"

namespace amr_bt_nodes
{

using nav_msgs::msg::OccupancyGrid;

GoalImpossible::GoalImpossible(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(group_, node_->get_node_base_interface());
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  // Map servers publish once and keep the message for late subscribers.
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  std::string map_topic = "/map", zone_topic = "/keepout_mask";
  getInput("map_topic", map_topic);
  getInput("zone_topic", zone_topic);
  map_sub_ = node_->create_subscription<OccupancyGrid>(
    map_topic, qos, [this](OccupancyGrid::ConstSharedPtr m) {map_ = m;}, options);
  zone_sub_ = node_->create_subscription<OccupancyGrid>(
    zone_topic, qos, [this](OccupancyGrid::ConstSharedPtr m) {zones_ = m;}, options);
}

BT::PortsList GoalImpossible::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot was asked to go"),
    BT::InputPort<double>("tolerance", 0.3, "How far from the goal the planner may end (m)"),
    BT::InputPort<double>("margin", 0.2, "Room the robot's centre needs on every side (m)"),
    BT::InputPort<std::string>("robot_frame", "base_footprint", "Robot frame"),
    BT::InputPort<std::string>("map_topic", "/map", "Saved map"),
    BT::InputPort<std::string>("zone_topic", "/keepout_mask", "No-go zones, if there are any")};
}

BT::NodeStatus GoalImpossible::tick()
{
  // The first look often only sets up the subscriptions, so give the map (and the zones,
  // if anyone publishes them) a moment to arrive.
  const auto patience = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  do {
    executor_.spin_some(std::chrono::milliseconds(10));
  } while ((!map_ || (!zones_ && zone_sub_->get_publisher_count() > 0)) &&
  std::chrono::steady_clock::now() < patience);
  const auto cannot_tell = [this](const char * why) {
      RCLCPP_WARN(node_->get_logger(), "GoalImpossible: can't judge the goal: %s", why);
      return BT::NodeStatus::FAILURE;
    };
  geometry_msgs::msg::PoseStamped goal, robot;
  if (!getInput("goal", goal)) {
    return cannot_tell("no goal given");
  }
  if (!map_) {
    return cannot_tell("no map received");
  }
  const std::string frame = map_->header.frame_id;
  double tolerance = 0.3, margin = 0.2;
  std::string robot_frame = "base_footprint";
  getInput("tolerance", tolerance);
  getInput("margin", margin);
  getInput("robot_frame", robot_frame);
  auto tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  const auto asked = goal;
  if (!nav2_util::transformPoseInTargetFrame(asked, goal, *tf, frame, 0.1)) {
    return cannot_tell("the goal's frame is unknown");
  }
  if (!nav2_util::getCurrentPose(robot, *tf, frame, robot_frame, 0.1)) {
    return cannot_tell("the robot's position is unknown");
  }

  const auto & info = map_->info;
  Grid grid;
  grid.width = info.width;
  grid.height = info.height;
  grid.resolution = info.resolution;
  grid.origin_x = info.origin.position.x;
  grid.origin_y = info.origin.position.y;
  grid.blocked.resize(map_->data.size());
  // The planner stays off walls and off unmapped space (allow_unknown: false).
  for (size_t k = 0; k < map_->data.size(); ++k) {
    grid.blocked[k] = map_->data[k] < 0 || map_->data[k] >= 100;
  }
  if (zones_) {
    const auto & z = zones_->info;
    for (int j = 0; j < grid.height; ++j) {
      for (int i = 0; i < grid.width; ++i) {
        const int zi = static_cast<int>(std::floor((grid.x(i) - z.origin.position.x) / z.resolution));
        const int zj = static_cast<int>(std::floor((grid.y(j) - z.origin.position.y) / z.resolution));
        if (zi >= 0 && zj >= 0 && zi < static_cast<int>(z.width) && zj < static_cast<int>(z.height) &&
          zones_->data[zj * z.width + zi] >= 100)
        {
          grid.blocked[j * grid.width + i] = 1;
        }
      }
    }
  }
  grow(grid, margin);

  const auto & g = goal.pose.position;
  const auto & r = robot.pose.position;
  switch (findRoute(grid, r.x, r.y, g.x, g.y, tolerance, 0.3)) {
    case Route::NONE:
      RCLCPP_ERROR(
        node_->get_logger(), "GoalImpossible: no route to (%.2f, %.2f) exists on the map%s. "
        "Giving up without moving.", g.x, g.y, zones_ ? " with its no-go zones" : "");
      return BT::NodeStatus::SUCCESS;
    case Route::UNKNOWN:
      return cannot_tell("the robot's position doesn't fit the map");
    default:
      return BT::NodeStatus::FAILURE;
  }
}

}  // namespace amr_bt_nodes
