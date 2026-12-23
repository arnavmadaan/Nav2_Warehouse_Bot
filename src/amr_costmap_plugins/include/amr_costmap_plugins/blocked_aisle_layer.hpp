// Nav2 costmap layer that remembers where the robot found unexpected obstacles, and keeps
// routes away from those places for a while, even after Nav2 clears its costmaps.
//
// Put it in the global costmap after the obstacle layer and before inflation:
//   plugins: [static_layer, obstacle_layer, blocked_aisle_layer, inflation_layer]
// Each update it looks at the costs the layers below it produced. A lethal cell that is
// free on the saved map is an unexpected obstacle; it goes into BlockedMemory. Then the
// remembered cost is painted onto the grid: the blockage itself as lethal while the memory
// is fresh, a fading below-lethal cost round it. A remembered spot the robot looks at and
// sees empty a few times is forgotten.
#ifndef AMR_COSTMAP_PLUGINS__BLOCKED_AISLE_LAYER_HPP_
#define AMR_COSTMAP_PLUGINS__BLOCKED_AISLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "amr_costmap_plugins/blocked_memory.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"

namespace amr_costmap_plugins
{

class BlockedAisleLayer : public nav2_costmap_2d::Layer
{
public:
  BlockedAisleLayer() = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;

  // Nav2's "clear costmap" calls reset() on every layer. Keeping the memory through that
  // is the point of this layer, so reset() leaves it alone (use the forget service).
  void reset() override {current_ = true;}
  bool isClearable() override {return false;}

private:
  bool freeOnSavedMap(double x, double y) const;
  // Close, in front of the laser, and nothing (mapped or seen now) between robot and spot.
  bool inClearView(const nav2_costmap_2d::Costmap2D & grid, double x, double y) const;
  void onMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);

  std::unique_ptr<BlockedMemory> memory_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr forget_srv_;
  mutable std::mutex mutex_;
  double now_ = 0.0;
  double map_margin_ = 0.2;   // metres of clear saved map needed round a new obstacle
  double learn_range_ = 4.0;  // metres: only learn obstacles this close (far hits are unreliable)
  double clear_range_ = 3.0;  // metres: how close a remembered spot must be to be "seen free"
  double clear_fov_ = 1.9;    // radians either side of straight ahead (laser sees 2.06)
  double robot_x_ = 0, robot_y_ = 0, robot_yaw_ = 0;
  // Area painted last time: repainted once more so faded memory is wiped off the grid.
  double last_min_x_ = 0, last_min_y_ = 0, last_max_x_ = 0, last_max_y_ = 0;
  bool painted_ = false;
  size_t last_confirmed_ = 0;
};

}  // namespace amr_costmap_plugins

#endif  // AMR_COSTMAP_PLUGINS__BLOCKED_AISLE_LAYER_HPP_
