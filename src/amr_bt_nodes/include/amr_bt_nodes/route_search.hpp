#pragma once

#include <cstdint>
#include <vector>

namespace amr_bt_nodes
{

/// A grid of places the robot's centre may be, in map coordinates.
struct Grid
{
  int width = 0, height = 0;
  double resolution = 0.05, origin_x = 0.0, origin_y = 0.0;
  std::vector<uint8_t> blocked;   // row by row, 1 = blocked

  bool inside(int i, int j) const {return i >= 0 && j >= 0 && i < width && j < height;}
  double x(int i) const {return origin_x + (i + 0.5) * resolution;}
  double y(int j) const {return origin_y + (j + 0.5) * resolution;}
  int col(double px) const;
  int row(double py) const;
};

/// Block every cell whose centre is closer than `margin` metres to a blocked one.
void grow(Grid & grid, double margin);

enum class Route { EXISTS, NONE, UNKNOWN };

/// Can the robot's centre get from the start to within `tolerance` of the goal?
/// UNKNOWN if there is no free cell within `start_slack` of the start: then the robot's
/// position doesn't fit the map, and the map can't be used to judge the goal.
Route findRoute(
  const Grid & grid, double start_x, double start_y, double goal_x, double goal_y,
  double tolerance, double start_slack);

}  // namespace amr_bt_nodes
