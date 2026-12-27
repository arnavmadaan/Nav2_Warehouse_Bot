#include "amr_bt_nodes/route_search.hpp"

#include <cmath>
#include <queue>
#include <utility>

namespace amr_bt_nodes
{

int Grid::col(double px) const {return static_cast<int>(std::floor((px - origin_x) / resolution));}
int Grid::row(double py) const {return static_cast<int>(std::floor((py - origin_y) / resolution));}

void grow(Grid & grid, double margin)
{
  const int m = static_cast<int>(std::ceil(margin / grid.resolution));
  std::vector<std::pair<int, int>> disc;
  for (int dj = -m; dj <= m; ++dj) {
    for (int di = -m; di <= m; ++di) {
      if (std::hypot(di, dj) * grid.resolution < margin) {
        disc.emplace_back(di, dj);
      }
    }
  }
  const auto before = grid.blocked;
  for (int j = 0; j < grid.height; ++j) {
    for (int i = 0; i < grid.width; ++i) {
      if (!before[j * grid.width + i]) {
        continue;
      }
      for (const auto & [di, dj] : disc) {
        if (grid.inside(i + di, j + dj)) {
          grid.blocked[(j + dj) * grid.width + i + di] = 1;
        }
      }
    }
  }
}

Route findRoute(
  const Grid & grid, double start_x, double start_y, double goal_x, double goal_y,
  double tolerance, double start_slack)
{
  std::vector<uint8_t> seen(grid.blocked);
  std::queue<std::pair<int, int>> todo;

  // Start from the nearest free cell: a few cm of localization error can put the robot's
  // centre on a blocked one. Only the nearest, so the search can't begin beyond a wall.
  double nearest = start_slack;
  int si = -1, sj = -1;
  const int r = static_cast<int>(std::ceil(start_slack / grid.resolution));
  const int ci = grid.col(start_x), cj = grid.row(start_y);
  for (int j = cj - r; j <= cj + r; ++j) {
    for (int i = ci - r; i <= ci + r; ++i) {
      if (!grid.inside(i, j) || grid.blocked[j * grid.width + i]) {
        continue;
      }
      const double d = std::hypot(grid.x(i) - start_x, grid.y(j) - start_y);
      if (d <= nearest) {
        nearest = d; si = i; sj = j;
      }
    }
  }
  if (si < 0) {
    return Route::UNKNOWN;
  }
  seen[sj * grid.width + si] = 1;
  todo.emplace(si, sj);
  while (!todo.empty()) {
    const auto [i, j] = todo.front();
    todo.pop();
    if (std::hypot(grid.x(i) - goal_x, grid.y(j) - goal_y) <= tolerance) {
      return Route::EXISTS;
    }
    for (int dj = -1; dj <= 1; ++dj) {
      for (int di = -1; di <= 1; ++di) {
        if (grid.inside(i + di, j + dj) && !seen[(j + dj) * grid.width + i + di]) {
          seen[(j + dj) * grid.width + i + di] = 1;
          todo.emplace(i + di, j + dj);
        }
      }
    }
  }
  return Route::NONE;
}

}  // namespace amr_bt_nodes
