#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "amr_bt_nodes/route_search.hpp"

using amr_bt_nodes::Grid;
using amr_bt_nodes::Route;
using amr_bt_nodes::findRoute;
using amr_bt_nodes::grow;

// '#' = blocked. One character is 0.1 m; the first row is y = 0.
static Grid draw(const std::vector<std::string> & rows)
{
  Grid g;
  g.resolution = 0.1;
  g.width = rows[0].size();
  g.height = rows.size();
  for (const auto & row : rows) {
    for (char c : row) {
      g.blocked.push_back(c == '#');
    }
  }
  return g;
}

TEST(RouteSearch, GoesRoundAWall)
{
  const auto g = draw({"....#....", "....#....", "........."});
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.85, 0.05, 0.01, 0.0), Route::EXISTS);
}

TEST(RouteSearch, FindsNoRouteThroughAClosedWall)
{
  const auto g = draw({"....#....", "....#....", "....#...."});
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.85, 0.05, 0.01, 0.0), Route::NONE);
}

TEST(RouteSearch, ToleranceReachesABlockedGoal)
{
  const auto g = draw({"....##...", "....##...", "....##..."});
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.45, 0.05, 0.05, 0.0), Route::NONE);
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.45, 0.05, 0.11, 0.0), Route::EXISTS);
}

TEST(RouteSearch, StartOnABlockedCellUsesTheNearestFreeOne)
{
  // Standing inside the wall, slightly to its left: must not be let out on the right.
  const auto g = draw({"...###...", "...###...", "...###..."});
  EXPECT_EQ(findRoute(g, 0.33, 0.15, 0.05, 0.15, 0.01, 0.3), Route::EXISTS);
  EXPECT_EQ(findRoute(g, 0.33, 0.15, 0.85, 0.15, 0.01, 0.3), Route::NONE);
}

TEST(RouteSearch, SaysUnknownWhenTheStartDoesNotFitTheMap)
{
  const auto g = draw({"#########", "#########", "########."});
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.85, 0.25, 0.01, 0.2), Route::UNKNOWN);
  EXPECT_EQ(findRoute(g, -5.0, -5.0, 0.85, 0.25, 0.01, 0.2), Route::UNKNOWN);
}

TEST(RouteSearch, GrowingClosesAGapThatIsTooNarrow)
{
  auto g = draw({
      "....#....", "....#....", ".........", "....#....", "....#...."});   // 0.1 m gap
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.85, 0.05, 0.01, 0.0), Route::EXISTS);
  grow(g, 0.15);
  EXPECT_EQ(findRoute(g, 0.05, 0.05, 0.85, 0.05, 0.01, 0.0), Route::NONE);
}
