#include "amr_costmap_plugins/blocked_memory.hpp"

#include <algorithm>
#include <cmath>

namespace amr_costmap_plugins
{

BlockedMemory::BlockedMemory(const MemoryParams & params)
: params_(params)
{
  params_.max_cost = std::min<uint8_t>(params_.max_cost, 252);
}

BlockedMemory::Key BlockedMemory::key(double x, double y) const
{
  return {static_cast<int>(std::floor(x / params_.cell_size)),
    static_cast<int>(std::floor(y / params_.cell_size))};
}

void BlockedMemory::observe(double x, double y, double t)
{
  Cell & c = cells_[key(x, y)];
  if (c.last_hit_update != t) {   // one hit per cell per update
    c.hits++;
    c.last_hit_update = t;
  }
  c.last_seen = std::max(c.last_seen, t);
}

double BlockedMemory::strength(const Cell & c, double t) const
{
  if (c.hits < params_.min_hits) {
    return 0.0;
  }
  const double age = std::max(0.0, t - c.last_seen);
  return std::exp(-age / params_.decay_time);
}

uint8_t BlockedMemory::cost(double x, double y, double t) const
{
  const int reach = static_cast<int>(std::ceil(params_.radius / params_.cell_size));
  const Key k = key(x, y);
  double best = 0.0;
  for (int i = k.first - reach; i <= k.first + reach; ++i) {
    for (int j = k.second - reach; j <= k.second + reach; ++j) {
      auto it = cells_.find({i, j});
      if (it == cells_.end()) {
        continue;
      }
      const double cx = (i + 0.5) * params_.cell_size, cy = (j + 0.5) * params_.cell_size;
      const double d = std::hypot(x - cx, y - cy);
      if (d > params_.radius) {
        continue;
      }
      const double falloff = d <= params_.radius / 2 ? 1.0 : 2.0 * (1.0 - d / params_.radius);
      best = std::max(best, strength(it->second, t) * falloff);
    }
  }
  return static_cast<uint8_t>(std::lround(best * params_.max_cost));
}

size_t BlockedMemory::prune(double t)
{
  for (auto it = cells_.begin(); it != cells_.end(); ) {
    const Cell & c = it->second;
    const bool faded = c.hits >= params_.min_hits &&
      strength(c, t) * params_.max_cost < params_.forget_below;
    // An unconfirmed cell is dropped if it wasn't seen again within a minute.
    const bool stale = c.hits < params_.min_hits && t - c.last_seen > 60.0;
    it = (faded || stale) ? cells_.erase(it) : std::next(it);
  }
  return cells_.size();
}

size_t BlockedMemory::confirmed() const
{
  return std::count_if(cells_.begin(), cells_.end(),
           [this](const auto & kv) {return kv.second.hits >= params_.min_hits;});
}

void BlockedMemory::forEach(double t, const std::function<void(double, double, double)> & f) const
{
  for (const auto & [k, c] : cells_) {
    const double s = strength(c, t);
    if (s > 0.0) {
      f((k.first + 0.5) * params_.cell_size, (k.second + 0.5) * params_.cell_size, s);
    }
  }
}

}  // namespace amr_costmap_plugins
