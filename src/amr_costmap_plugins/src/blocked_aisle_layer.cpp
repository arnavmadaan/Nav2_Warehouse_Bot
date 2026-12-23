#include "amr_costmap_plugins/blocked_aisle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr_costmap_plugins
{

using nav2_costmap_2d::LETHAL_OBSTACLE;

void BlockedAisleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("BlockedAisleLayer: node is gone");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("map_topic", rclcpp::ParameterValue(std::string("/map")));
  declareParameter("decay_time", rclcpp::ParameterValue(600.0));
  declareParameter("radius", rclcpp::ParameterValue(1.0));
  declareParameter("max_cost", rclcpp::ParameterValue(200));
  declareParameter("min_hits", rclcpp::ParameterValue(3));
  declareParameter("min_points", rclcpp::ParameterValue(3));
  declareParameter("learn_range", rclcpp::ParameterValue(4.0));
  declareParameter("cell_size", rclcpp::ParameterValue(0.25));
  declareParameter("map_margin", rclcpp::ParameterValue(0.2));
  declareParameter("core_radius", rclcpp::ParameterValue(0.35));
  declareParameter("block_strength", rclcpp::ParameterValue(0.5));
  declareParameter("clear_after", rclcpp::ParameterValue(3));
  declareParameter("clear_range", rclcpp::ParameterValue(3.0));

  MemoryParams p;
  std::string map_topic;
  int max_cost = 200;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".map_topic", map_topic);
  node->get_parameter(name_ + ".decay_time", p.decay_time);
  node->get_parameter(name_ + ".radius", p.radius);
  node->get_parameter(name_ + ".max_cost", max_cost);
  node->get_parameter(name_ + ".min_hits", p.min_hits);
  node->get_parameter(name_ + ".min_points", p.min_points);
  node->get_parameter(name_ + ".learn_range", learn_range_);
  node->get_parameter(name_ + ".cell_size", p.cell_size);
  node->get_parameter(name_ + ".map_margin", map_margin_);
  node->get_parameter(name_ + ".core_radius", p.core_radius);
  node->get_parameter(name_ + ".block_strength", p.block_strength);
  node->get_parameter(name_ + ".clear_after", p.clear_after);
  node->get_parameter(name_ + ".clear_range", clear_range_);
  p.max_cost = static_cast<uint8_t>(std::clamp(max_cost, 1, 252));
  memory_ = std::make_unique<BlockedMemory>(p);

  // The saved map tells us what is *expected* to be there.
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&BlockedAisleLayer::onMap, this, std::placeholders::_1));

  forget_srv_ = node->create_service<std_srvs::srv::Empty>(
    name_ + "/forget",
    [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>) {
      std::lock_guard<std::mutex> lock(mutex_);
      memory_->forget();
      RCLCPP_INFO(logger_, "%s: memory cleared on request", name_.c_str());
    });

  RCLCPP_INFO(
    logger_, "%s: remembering blocked places for %.0f s (radius %.2f m, max cost %d)",
    name_.c_str(), p.decay_time, p.radius, p.max_cost);
  current_ = true;
}

void BlockedAisleLayer::onMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
{
  std::lock_guard<std::mutex> lock(mutex_);
  map_ = map;
}

bool BlockedAisleLayer::freeOnSavedMap(double x, double y) const
{
  if (!map_) {
    return false;
  }
  const auto & info = map_->info;
  const int i = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int j = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  if (i < 0 || j < 0 || i >= static_cast<int>(info.width) || j >= static_cast<int>(info.height)) {
    return false;
  }
  // Free means: known and free here AND for map_margin all round. A small localization
  // error shifts walls by a few cm in the laser's view; without the margin, those
  // shifted wall edges would be remembered as new obstacles.
  const int m = static_cast<int>(std::ceil(map_margin_ / info.resolution));
  for (int dj = -m; dj <= m; ++dj) {
    for (int di = -m; di <= m; ++di) {
      const int ii = i + di, jj = j + dj;
      if (ii < 0 || jj < 0 || ii >= static_cast<int>(info.width) ||
        jj >= static_cast<int>(info.height))
      {
        return false;
      }
      const int8_t v = map_->data[jj * info.width + ii];
      if (v < 0 || v >= 50) {   // unknown (-1) or occupied
        return false;
      }
    }
  }
  return true;
}

bool BlockedAisleLayer::inClearView(
  const nav2_costmap_2d::Costmap2D & grid, double x, double y) const
{
  const double dx = x - robot_x_, dy = y - robot_y_;
  const double d = std::hypot(dx, dy);
  if (d > clear_range_ || d < 0.3) {
    return false;
  }
  const double bearing = std::remainder(std::atan2(dy, dx) - robot_yaw_, 2 * M_PI);
  if (std::fabs(bearing) > clear_fov_) {
    return false;
  }
  // Walk the line robot -> spot: a rack or wall on the saved map, or anything the laser
  // sees now (the obstacle itself, seen from its far side), blocks the view.
  const auto & info = map_->info;
  const int n = static_cast<int>(std::ceil(d / (info.resolution * 0.5)));
  for (int k = 1; k < n - 2; ++k) {
    const double px = robot_x_ + dx * k / n, py = robot_y_ + dy * k / n;
    const int i = static_cast<int>(std::floor((px - info.origin.position.x) / info.resolution));
    const int j = static_cast<int>(std::floor((py - info.origin.position.y) / info.resolution));
    if (i < 0 || j < 0 || i >= static_cast<int>(info.width) || j >= static_cast<int>(info.height)) {
      return false;
    }
    if (map_->data[j * info.width + i] >= 50) {
      return false;
    }
    unsigned int gi, gj;
    if (grid.worldToMap(px, py, gi, gj) && grid.getCost(gi, gj) == LETHAL_OBSTACLE) {
      return false;
    }
  }
  return true;
}

void BlockedAisleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  robot_yaw_ = robot_yaw;
  now_ = clock_->now().seconds();
  memory_->prune(now_);

  // Paint wherever memory is now, plus wherever it was painted last time.
  double lo_x = std::numeric_limits<double>::max(), lo_y = lo_x;
  double hi_x = std::numeric_limits<double>::lowest(), hi_y = hi_x;
  const double r = memory_->params().radius + memory_->params().cell_size;
  memory_->forEach(now_, [&](double x, double y, double) {
      lo_x = std::min(lo_x, x - r); hi_x = std::max(hi_x, x + r);
      lo_y = std::min(lo_y, y - r); hi_y = std::max(hi_y, y + r);
    });
  if (painted_) {
    lo_x = std::min(lo_x, last_min_x_); hi_x = std::max(hi_x, last_max_x_);
    lo_y = std::min(lo_y, last_min_y_); hi_y = std::max(hi_y, last_max_y_);
  }
  if (lo_x <= hi_x) {
    *min_x = std::min(*min_x, lo_x); *max_x = std::max(*max_x, hi_x);
    *min_y = std::min(*min_y, lo_y); *max_y = std::max(*max_y, hi_y);
  }
}

void BlockedAisleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);

  // 1. Learn: lethal cells from the layers below that the saved map says are free, close
  //    enough to the robot to trust; the memory keeps only solid clusters of them.
  int lethal = 0;
  std::vector<std::pair<double, double>> unexpected;
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      if (grid.getCost(i, j) != LETHAL_OBSTACLE) {
        continue;
      }
      ++lethal;
      double x, y;
      grid.mapToWorld(i, j, x, y);
      if (std::hypot(x - robot_x_, y - robot_y_) <= learn_range_ && freeOnSavedMap(x, y)) {
        unexpected.emplace_back(x, y);
      }
    }
  }
  const size_t learned = memory_->observeScan(unexpected, now_);

  // 2. Unlearn: remembered spots in clear view with nothing lethal there now. Must look at
  //    the grid before step 3 paints the memory onto it.
  const auto & p = memory_->params();
  if (map_) {
    std::vector<std::pair<double, double>> seen_free;
    memory_->forEach(now_, [&](double cx, double cy, double) {
        if (!inClearView(grid, cx, cy)) {
          return;
        }
        unsigned int i0, j0, i1, j1;
        const double h = p.cell_size / 2;
        if (!grid.worldToMap(cx - h, cy - h, i0, j0) || !grid.worldToMap(cx + h, cy + h, i1, j1)) {
          return;
        }
        if (static_cast<int>(i0) < min_i || static_cast<int>(j0) < min_j ||
          static_cast<int>(i1) >= max_i || static_cast<int>(j1) >= max_j)
        {
          return;   // outside this update's window: the grid there is stale
        }
        for (unsigned int j = j0; j <= j1; ++j) {
          for (unsigned int i = i0; i <= i1; ++i) {
            if (grid.getCost(i, j) == LETHAL_OBSTACLE) {
              return;
            }
          }
        }
        seen_free.emplace_back(cx, cy);
      });
    for (const auto & [x, y] : seen_free) {
      memory_->seenFree(x, y, now_);
    }
  }

  // 3. Paint: the fresh blockage itself as lethal, a fading cost round it; never lower a cost.
  const double res = grid.getResolution();
  const int reach = static_cast<int>(std::ceil(p.radius / res));
  double lo_x = std::numeric_limits<double>::max(), lo_y = lo_x;
  double hi_x = std::numeric_limits<double>::lowest(), hi_y = hi_x;
  memory_->forEach(now_, [&](double cx, double cy, double strength) {
      unsigned int ci, cj;
      if (!grid.worldToMap(cx, cy, ci, cj)) {
        return;
      }
      lo_x = std::min(lo_x, cx - p.radius); hi_x = std::max(hi_x, cx + p.radius);
      lo_y = std::min(lo_y, cy - p.radius); hi_y = std::max(hi_y, cy + p.radius);
      for (int j = std::max(min_j, static_cast<int>(cj) - reach);
      j < std::min(max_j, static_cast<int>(cj) + reach + 1); ++j)
      {
        for (int i = std::max(min_i, static_cast<int>(ci) - reach);
        i < std::min(max_i, static_cast<int>(ci) + reach + 1); ++i)
        {
          double x, y;
          grid.mapToWorld(i, j, x, y);
          const double d = std::hypot(x - cx, y - cy);
          if (d > p.radius) {
            continue;
          }
          const double falloff = d <= p.radius / 2 ? 1.0 : 2.0 * (1.0 - d / p.radius);
          auto c = static_cast<unsigned char>(std::lround(strength * falloff * p.max_cost));
          if (d <= p.core_radius && strength >= p.block_strength) {
            c = LETHAL_OBSTACLE;
          }
          if (c > grid.getCost(i, j)) {
            grid.setCost(i, j, c);
          }
        }
      }
    });
  RCLCPP_DEBUG(
    logger_, "%s: bounds [%d,%d]x[%d,%d] lethal %d new cells %zu remembered %zu map %s painted x %.2f..%.2f",
    name_.c_str(), min_i, max_i, min_j, max_j, lethal, learned, memory_->size(),
    map_ ? "yes" : "NO", lo_x, hi_x);
  painted_ = lo_x <= hi_x;
  if (painted_) {
    last_min_x_ = lo_x; last_min_y_ = lo_y; last_max_x_ = hi_x; last_max_y_ = hi_y;
  }
  const size_t n = memory_->confirmed();
  if (n != last_confirmed_) {
    RCLCPP_INFO(logger_, "%s: %zu blocked places remembered", name_.c_str(), n);
    last_confirmed_ = n;
  }
}

}  // namespace amr_costmap_plugins

PLUGINLIB_EXPORT_CLASS(amr_costmap_plugins::BlockedAisleLayer, nav2_costmap_2d::Layer)
