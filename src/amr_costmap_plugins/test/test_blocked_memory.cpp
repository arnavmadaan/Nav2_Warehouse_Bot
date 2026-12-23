// Unit tests for the memory maths. No ROS, no simulator.
#include <gtest/gtest.h>

#include "amr_costmap_plugins/blocked_memory.hpp"

using amr_costmap_plugins::BlockedMemory;
using amr_costmap_plugins::MemoryParams;

namespace
{
MemoryParams params()
{
  MemoryParams p;
  p.decay_time = 100.0;
  p.radius = 1.0;
  p.max_cost = 200;
  p.min_hits = 2;
  p.cell_size = 0.25;
  return p;
}

// Seen in two separate updates, so it counts.
BlockedMemory confirmed_at(double x, double y, double t)
{
  BlockedMemory m(params());
  m.observe(x, y, t - 1.0);
  m.observe(x, y, t);
  return m;
}
}  // namespace

TEST(BlockedMemory, OneSightingIsNotEnough)
{
  BlockedMemory m(params());
  m.observe(5.0, 0.0, 10.0);
  m.observe(5.0, 0.0, 10.0);   // same update: still one hit
  EXPECT_EQ(m.cost(5.0, 0.0, 10.0), 0);
  EXPECT_EQ(m.confirmed(), 0u);
}

TEST(BlockedMemory, TwoUpdatesConfirmAtFullCost)
{
  auto m = confirmed_at(5.1, 0.1, 10.0);
  EXPECT_EQ(m.confirmed(), 1u);
  EXPECT_EQ(m.cost(5.1, 0.1, 10.0), 200);
}

TEST(BlockedMemory, NeverReachesLethal)
{
  MemoryParams p = params();
  p.max_cost = 254;            // asked for lethal: must be capped below inscribed (253)
  BlockedMemory m(p);
  m.observe(0.1, 0.1, 0.0);
  m.observe(0.1, 0.1, 1.0);
  EXPECT_LT(m.cost(0.1, 0.1, 1.0), 253);
}

TEST(BlockedMemory, FadesExponentiallyWithTime)
{
  auto m = confirmed_at(5.1, 0.1, 10.0);
  const int now = m.cost(5.1, 0.1, 10.0);
  const int later = m.cost(5.1, 0.1, 110.0);    // one decay_time later: ~37%
  EXPECT_NEAR(later, 200 * 0.3679, 1.0);
  EXPECT_LT(later, now);
  EXPECT_LT(m.cost(5.1, 0.1, 10.0 + 6 * 100.0), 1);
}

TEST(BlockedMemory, SeeingItAgainRefreshesTheMemory)
{
  auto m = confirmed_at(5.1, 0.1, 10.0);
  m.observe(5.1, 0.1, 200.0);
  EXPECT_EQ(m.cost(5.1, 0.1, 200.0), 200);
}

TEST(BlockedMemory, SpreadsRoundTheCellAndStops)
{
  auto m = confirmed_at(5.125, 0.125, 0.0);            // centre of a 0.25 m cell
  EXPECT_EQ(m.cost(5.125 + 0.4, 0.125, 0.0), 200);     // within radius/2: full
  const int mid = m.cost(5.125 + 0.75, 0.125, 0.0);    // falling off
  EXPECT_GT(mid, 0);
  EXPECT_LT(mid, 200);
  EXPECT_EQ(m.cost(5.125 + 1.1, 0.125, 0.0), 0);       // beyond radius
}

TEST(BlockedMemory, PruneDropsFadedAndStaleCells)
{
  auto m = confirmed_at(5.1, 0.1, 0.0);
  m.observe(9.0, 0.0, 0.0);                    // a single, never-confirmed sighting
  EXPECT_EQ(m.prune(1.0), 2u);
  EXPECT_EQ(m.prune(100.0), 1u);               // the lone sighting is stale after 60 s
  EXPECT_EQ(m.prune(10000.0), 0u);             // the real one has faded away
}

TEST(BlockedMemory, ForgetClearsEverything)
{
  auto m = confirmed_at(5.1, 0.1, 0.0);
  m.forget();
  EXPECT_EQ(m.size(), 0u);
  EXPECT_EQ(m.cost(5.1, 0.1, 0.0), 0);
}

TEST(BlockedMemory, FreshBlockageIsBlockedThenOnlyExpensive)
{
  auto m = confirmed_at(5.125, 0.125, 0.0);
  EXPECT_TRUE(m.blocked(5.125, 0.125, 0.0));
  EXPECT_TRUE(m.blocked(5.125 + 0.3, 0.125, 0.0));     // within core_radius
  EXPECT_FALSE(m.blocked(5.125 + 0.6, 0.125, 0.0));    // outside the core: cost only
  EXPECT_GT(m.cost(5.125 + 0.6, 0.125, 0.0), 0);
  EXPECT_FALSE(m.blocked(5.125, 0.125, 80.0));         // older than decay_time * ln 2 (69 s)
  EXPECT_GT(m.cost(5.125, 0.125, 80.0), 0);            // ... but still remembered
}

TEST(BlockedMemory, ForgottenAfterBeingSeenFreeThreeTimes)
{
  auto m = confirmed_at(5.1, 0.1, 0.0);
  m.seenFree(5.1, 0.1, 1.0);
  m.seenFree(5.1, 0.1, 1.0);                           // same update: counts once
  m.seenFree(5.1, 0.1, 2.0);
  EXPECT_TRUE(m.remembers(5.1, 0.1));
  m.seenFree(5.1, 0.1, 3.0);
  EXPECT_FALSE(m.remembers(5.1, 0.1));
  EXPECT_EQ(m.cost(5.1, 0.1, 3.0), 0);
}

TEST(BlockedMemory, SightingInBetweenResetsTheFreeCount)
{
  auto m = confirmed_at(5.1, 0.1, 0.0);
  m.seenFree(5.1, 0.1, 1.0);
  m.seenFree(5.1, 0.1, 2.0);
  m.observe(5.1, 0.1, 3.0);                            // it's back
  m.seenFree(5.1, 0.1, 4.0);
  m.seenFree(5.1, 0.1, 5.0);
  EXPECT_TRUE(m.remembers(5.1, 0.1));
}

TEST(BlockedMemory, ScatteredHitsAreIgnored)
{
  MemoryParams p = params();
  p.min_points = 3;
  BlockedMemory m(p);
  // Two stray points in one cell, one in another: none is a solid obstacle.
  const std::vector<std::pair<double, double>> stray{{5.01, 0.01}, {5.2, 0.2}, {7.1, 1.1}};
  EXPECT_EQ(m.observeScan(stray, 1.0), 0u);
  EXPECT_EQ(m.observeScan(stray, 2.0), 0u);
  EXPECT_EQ(m.size(), 0u);
}

TEST(BlockedMemory, SolidObstacleIsLearned)
{
  MemoryParams p = params();
  p.min_points = 3;
  BlockedMemory m(p);
  // A crate face: a line of points 5 cm apart across x = 5.1.
  std::vector<std::pair<double, double>> face;
  for (int k = 0; k < 10; ++k) {
    face.emplace_back(5.1, 0.01 + 0.05 * k);
  }
  EXPECT_EQ(m.observeScan(face, 1.0), 2u);   // y 0..0.5 spans two 0.25 m cells
  m.observeScan(face, 2.0);
  EXPECT_EQ(m.confirmed(), 2u);
  EXPECT_TRUE(m.blocked(5.1, 0.1, 2.0));
}
