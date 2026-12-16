#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include "courier_navigation/astar.hpp"

using namespace courier_navigation;

// Independent reference: Dijkstra over explicit edges, without A*'s heuristic.
double reference_cost(const Grid & grid, size_t start, size_t goal, double weight)
{
  using Pair = std::pair<double, size_t>;
  std::priority_queue<Pair, std::vector<Pair>, std::greater<Pair>> queue;
  std::vector<double> dist(grid.costs.size(), std::numeric_limits<double>::infinity());
  dist[start] = 0; queue.push({0, start});
  while (!queue.empty()) {
    auto [cost, cell] = queue.top(); queue.pop();
    if (cost > dist[cell]) {continue;}
    if (cell == goal) {return cost;}
    int x = cell % grid.width, y = cell / grid.width;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        int nx = x + dx, ny = y + dy;
        if ((!dx && !dy) || nx < 0 || ny < 0 || nx >= int(grid.width) || ny >= int(grid.height)) {continue;}
        size_t next = ny * grid.width + nx;
        if (grid.costs[next] >= 253) {continue;}
        if (dx && dy && (grid.costs[y * grid.width + nx] >= 253 ||
          grid.costs[ny * grid.width + x] >= 253)) {continue;}
        double candidate = cost + std::hypot(dx, dy) *
          (1 + weight * (double(grid.costs[cell]) + grid.costs[next]) / 504.0);
        if (candidate < dist[next]) {dist[next] = candidate; queue.push({candidate, next});}
      }
    }
  }
  return std::numeric_limits<double>::infinity();
}

TEST(AStar, ShortestDiagonalOnOpenMap)
{
  Grid grid{10, 10, std::vector<uint8_t>(100, 0)};
  auto result = astar(grid, 0, 99);
  ASSERT_EQ(result.status, SearchStatus::Success);
  EXPECT_NEAR(result.cost, 9 * std::sqrt(2.), 1e-10);
  EXPECT_EQ(result.cells.front(), 0u); EXPECT_EQ(result.cells.back(), 99u);
}

TEST(AStar, DoesNotCutCornersOrTraverseInscribedCells)
{
  Grid grid{2, 2, {0, 253, 254, 0}};
  EXPECT_EQ(astar(grid, 0, 3).status, SearchStatus::NoPath);
  grid.costs[1] = 0;
  auto result = astar(grid, 0, 3);
  ASSERT_EQ(result.status, SearchStatus::Success);
  EXPECT_NEAR(result.cost, 2., 1e-10);
}

TEST(AStar, FreshMapReplansAndDetectsDisconnectedGoal)
{
  Grid grid{7, 7, std::vector<uint8_t>(49, 0)};
  auto before = astar(grid, 21, 27);
  for (unsigned y = 0; y < 6; ++y) {grid.costs[y * 7 + 3] = 254;}
  auto after = astar(grid, 21, 27);
  ASSERT_EQ(after.status, SearchStatus::Success);
  EXPECT_GT(after.cost, before.cost);
  EXPECT_NE(after.cells, before.cells);
  grid.costs[6 * 7 + 3] = 254;
  EXPECT_EQ(astar(grid, 21, 27).status, SearchStatus::NoPath);
}

TEST(AStar, UnknownSpaceIsExplicitlyOptIn)
{
  Grid grid{3, 1, {0, 255, 0}};
  EXPECT_EQ(astar(grid, 0, 2).status, SearchStatus::NoPath);
  SearchOptions options; options.allow_unknown = true;
  EXPECT_EQ(astar(grid, 0, 2, options).status, SearchStatus::Success);
  grid.costs[2] = 254;
  EXPECT_EQ(astar(grid, 0, 2, options).status, SearchStatus::NoPath);
}

TEST(AStar, SameCellAndInvalidInputs)
{
  Grid grid{1, 1, {0}};
  auto same = astar(grid, 0, 0);
  EXPECT_EQ(same.cells, std::vector<size_t>{0}); EXPECT_EQ(same.cost, 0.);
  EXPECT_THROW(astar(grid, 0, 1), std::invalid_argument);
  EXPECT_THROW(astar(Grid{0, 1, {}}, 0, 0), std::invalid_argument);
  EXPECT_THROW(astar(Grid{3, 3, {0}}, 0, 0), std::invalid_argument);
  SearchOptions options; options.cost_weight = -1;
  EXPECT_THROW(astar(grid, 0, 0, options), std::invalid_argument);
}

TEST(AStar, CancellationAndTimeLimit)
{
  Grid grid{500, 500, std::vector<uint8_t>(250000, 0)};
  EXPECT_EQ(astar(grid, 0, 249999, {}, [](){return true;}).status, SearchStatus::Canceled);
  unsigned checks = 0;
  EXPECT_EQ(astar(grid, 0, 249999, {}, [&](){return ++checks > 2;}).status, SearchStatus::Canceled);
  SearchOptions options; options.max_time = 1e-12;
  EXPECT_EQ(astar(grid, 0, 249999, options).status, SearchStatus::TimedOut);
}

TEST(AStar, MatchesDijkstraOnRandomWeightedMaps)
{
  std::mt19937 random(42);
  for (unsigned trial = 0; trial < 50; ++trial) {
    Grid grid{16, 13, std::vector<uint8_t>(208)};
    for (auto & cost : grid.costs) {cost = random() % 5 == 0 ? 254 : random() % 253;}
    grid.costs.front() = grid.costs.back() = 0;
    SearchOptions options; options.cost_weight = trial % 4;
    auto result = astar(grid, 0, 207, options);
    double expected = reference_cost(grid, 0, 207, options.cost_weight);
    if (std::isfinite(expected)) {
      ASSERT_EQ(result.status, SearchStatus::Success) << trial;
      EXPECT_NEAR(result.cost, expected, 1e-8) << trial;
      for (auto cell : result.cells) {EXPECT_LT(grid.costs[cell], 253);}
    } else {EXPECT_EQ(result.status, SearchStatus::NoPath) << trial;}
  }
}
