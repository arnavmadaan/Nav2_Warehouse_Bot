// Loads the plugin library the way bt_navigator does and runs each node on real topics
// and a real service.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_ros/buffer.h"

using namespace std::chrono_literals;
using nav_msgs::msg::OccupancyGrid;
using std_srvs::srv::Empty;

class BtNodes : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("bt_under_test");
    world_ = std::make_shared<rclcpp::Node>("fake_world");
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    executor_.add_node(world_);
    thread_ = std::thread([this] {executor_.spin();});
    board_ = BT::Blackboard::create();
    board_->set("node", node_);
    board_->set("tf_buffer", tf_);
    factory_.registerFromPlugin(std::getenv("AMR_BT_LIB"));
  }
  void TearDown() override
  {
    while (!executor_.is_spinning()) {
      std::this_thread::sleep_for(1ms);
    }
    executor_.cancel();
    thread_.join();
  }

  // An empty 4 x 2 m room; `wall` closes it off at x = 2 m.
  OccupancyGrid room(bool wall)
  {
    OccupancyGrid m;
    m.header.frame_id = "map";
    m.info.resolution = 0.05;
    m.info.width = 80;
    m.info.height = 40;
    m.data.assign(80 * 40, 0);
    for (int j = 0; wall && j < 40; ++j) {
      m.data[j * 80 + 40] = 100;
    }
    return m;
  }
  rclcpp::Publisher<OccupancyGrid>::SharedPtr publish(const std::string & topic, const OccupancyGrid & m)
  {
    auto pub = world_->create_publisher<OccupancyGrid>(topic, rclcpp::QoS(1).transient_local().reliable());
    pub->publish(m);
    return pub;
  }
  void robotAt(double x, double y)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_footprint";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.w = 1.0;
    tf_->setTransform(t, "test", true);
  }
  BT::Tree tree(const std::string & node)
  {
    return factory_.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\">" + node + "</BehaviorTree></root>", board_);
  }
  BT::NodeStatus judge(double x, double y)
  {
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.w = 1.0;
    board_->set("goal", goal);
    auto t = tree("<GoalImpossible goal=\"{goal}\"/>");
    std::this_thread::sleep_for(500ms);   // let the map arrive
    return t.tickOnce();
  }
  BT::NodeStatus finish(BT::Tree & t)
  {
    auto status = BT::NodeStatus::RUNNING;
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < end) {
      status = t.tickOnce();
      std::this_thread::sleep_for(10ms);
    }
    return status;
  }

  rclcpp::Node::SharedPtr node_, world_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  BT::Blackboard::Ptr board_;
  BT::BehaviorTreeFactory factory_;
};

TEST_F(BtNodes, GoalInAnOpenRoomIsPossible)
{
  auto map = publish("/map", room(false));
  robotAt(0.5, 1.0);
  EXPECT_EQ(judge(3.5, 1.0), BT::NodeStatus::FAILURE);
}

TEST_F(BtNodes, GoalBehindAMappedWallIsImpossible)
{
  auto map = publish("/map", room(true));
  robotAt(0.5, 1.0);
  EXPECT_EQ(judge(3.5, 1.0), BT::NodeStatus::SUCCESS);
}

TEST_F(BtNodes, GoalBehindANoGoZoneIsImpossible)
{
  auto map = publish("/map", room(false));
  auto zone = publish("/keepout_mask", room(true));
  robotAt(0.5, 1.0);
  EXPECT_EQ(judge(3.5, 1.0), BT::NodeStatus::SUCCESS);
}

TEST_F(BtNodes, NeverGivesUpWithoutEvidence)
{
  robotAt(0.5, 1.0);
  EXPECT_EQ(judge(3.5, 1.0), BT::NodeStatus::FAILURE);      // no map
}

TEST_F(BtNodes, NeverGivesUpWithoutTheRobotsPosition)
{
  auto map = publish("/map", room(true));
  EXPECT_EQ(judge(3.5, 1.0), BT::NodeStatus::FAILURE);
}

TEST_F(BtNodes, ForgetCallsTheService)
{
  std::atomic<int> calls{0};
  auto srv = world_->create_service<Empty>(
    "/forget_ok", [&](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {++calls;});
  auto t = tree("<ForgetBlockedMemory service_name=\"/forget_ok\"/>");
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(calls, 1);
}

TEST_F(BtNodes, ForgetFailsAtOnceWhenTheLayerIsNotRunning)
{
  auto t = tree("<ForgetBlockedMemory service_name=\"/nobody\"/>");
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(BtNodes, ForgetGivesUpOnASilentService)
{
  // Takes the request but never sends an answer.
  auto srv = world_->create_service<Empty>(
    "/silent", [](std::shared_ptr<rclcpp::Service<Empty>>, std::shared_ptr<rmw_request_id_t>,
    Empty::Request::SharedPtr) {});
  auto t = tree("<ForgetBlockedMemory service_name=\"/silent\" timeout_ms=\"300\"/>");
  std::this_thread::sleep_for(500ms);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(finish(t), BT::NodeStatus::FAILURE);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
