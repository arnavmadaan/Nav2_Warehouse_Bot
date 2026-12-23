// Memory of places where the robot found its way blocked. Plain C++, no ROS, so it can
// be unit-tested on its own. The costmap layer (blocked_aisle_layer.hpp) wraps it.
//
// Each observation of an unexpected obstacle is stored in a coarse cell (default 0.25 m).
// observeScan() only takes a cell that holds at least `min_points` obstacle points in one
// update (a solid thing, not a stray beam), and a cell counts once it has been seen in
// `min_hits` separate updates (so a passing glitch doesn't block an aisle). Its cost then fades with time since it was last seen:
//
//     cost = max_cost * exp(-(now - last_seen) / decay_time)
//
// and spreads round the cell: full strength out to radius/2, falling to zero at `radius`.
// That spread cost (max_cost) is below Nav2's "lethal" and "inscribed" costs: it only makes
// routes near a remembered blockage expensive.
//
// The blockage itself (within core_radius of a cell) counts as blocked while the memory
// is fresh (strength >= block_strength, about 7 minutes with the defaults). A cell is
// forgotten early once the robot has looked at the spot and seen it free in `clear_after`
// separate updates: "avoid it until you see it's gone".
#ifndef AMR_COSTMAP_PLUGINS__BLOCKED_MEMORY_HPP_
#define AMR_COSTMAP_PLUGINS__BLOCKED_MEMORY_HPP_

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>

namespace amr_costmap_plugins
{

struct MemoryParams
{
  double decay_time = 600.0;    // seconds for the cost to fall to 37% (1/e)
  double radius = 1.0;          // metres the cost spreads around each remembered cell
  uint8_t max_cost = 200;       // must stay below 253
  int min_hits = 3;             // separate updates a cell must be seen in before it counts
  int min_points = 3;           // obstacle points one cell needs in one update (observeScan)
  double cell_size = 0.25;      // metres; memory is coarser than the costmap
  double forget_below = 1.0;    // drop a cell once its cost would fall below this
  double core_radius = 0.35;    // metres round a cell that count as blocked while fresh
  double block_strength = 0.5;  // fresh = strength at least this (age < decay_time * ln 2)
  int clear_after = 3;          // separate updates seen free before a cell is forgotten
};

class BlockedMemory
{
public:
  explicit BlockedMemory(const MemoryParams & params = MemoryParams());

  // An unexpected obstacle was seen at world point (x, y) during the update at time t.
  // Several points in one update count as one hit per cell.
  void observe(double x, double y, double t);

  // All the unexpected obstacle points of one update. Only cells holding at least
  // `min_points` of them are observed: scattered single hits (a beam glancing off a rack
  // far away, the edge of something the map drew a little small) are ignored.
  // Returns how many cells were observed.
  size_t observeScan(const std::vector<std::pair<double, double>> & points, double t);

  // The spot (x, y) was in clear view during the update at time t and nothing was there.
  // After `clear_after` such updates (with no sighting in between) the cell is forgotten.
  void seenFree(double x, double y, double t);

  // Remembered cost at world point (x, y) at time t (0 if nothing remembered there).
  uint8_t cost(double x, double y, double t) const;

  // True if (x, y) is within core_radius of a fresh, confirmed blockage.
  bool blocked(double x, double y, double t) const;

  // Is there a confirmed cell whose centre is in the same memory cell as (x, y)?
  bool remembers(double x, double y) const;

  // Call each update: drops cells that have faded away. Returns how many are left.
  size_t prune(double t);

  void forget() {cells_.clear();}
  size_t size() const {return cells_.size();}
  size_t confirmed() const;
  const MemoryParams & params() const {return params_;}

  // Calls f(x, y, strength 0..1) for every confirmed cell centre, for painting a grid.
  void forEach(double t, const std::function<void(double, double, double)> & f) const;

private:
  struct Cell
  {
    int hits = 0;
    double last_seen = 0.0;
    double last_hit_update = -std::numeric_limits<double>::infinity();  // update that last counted
    int free_updates = 0;
    double last_free_update = -std::numeric_limits<double>::infinity();
  };
  using Key = std::pair<int, int>;
  Key key(double x, double y) const;
  double strength(const Cell & c, double t) const;

  MemoryParams params_;
  std::map<Key, Cell> cells_;
};

}  // namespace amr_costmap_plugins

#endif  // AMR_COSTMAP_PLUGINS__BLOCKED_MEMORY_HPP_
