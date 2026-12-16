#include "courier_navigation/astar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace courier_navigation
{
bool traversable(uint8_t cost, bool allow_unknown)
{
  return cost < 253 || (cost == 255 && allow_unknown);
}

SearchResult astar(
  const Grid & grid, size_t start, size_t goal, const SearchOptions & options,
  const std::function<bool()> & canceled)
{
  const size_t count = static_cast<size_t>(grid.width) * grid.height;
  if (!grid.width || !grid.height || grid.costs.size() != count || start >= count ||
    goal >= count || !std::isfinite(options.cost_weight) || options.cost_weight < 0 ||
    !std::isfinite(options.max_time) || options.max_time <= 0)
  {
    throw std::invalid_argument("Invalid A* grid, endpoints or options");
  }
  SearchResult result;
  if (canceled && canceled()) {result.status = SearchStatus::Canceled; return result;}
  if (!traversable(grid.costs[start], options.allow_unknown) ||
    !traversable(grid.costs[goal], options.allow_unknown)) {return result;}
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(options.max_time);
  auto heuristic = [&](size_t cell) {
      const double dx = std::abs(static_cast<int>(cell % grid.width) -
        static_cast<int>(goal % grid.width));
      const double dy = std::abs(static_cast<int>(cell / grid.width) -
        static_cast<int>(goal / grid.width));
      // Octile distance is a lower bound: every edge costs at least its length.
      return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
    };
  auto penalty = [&](size_t cell) {return std::min<unsigned>(grid.costs[cell], 252) / 252.0;};
  struct Entry {double f; double g; size_t cell;};
  auto greater = [](const Entry & a, const Entry & b) {
      if (a.f != b.f) {return a.f > b.f;}
      if (a.g != b.g) {return a.g < b.g;}
      return a.cell > b.cell;
    };
  std::priority_queue<Entry, std::vector<Entry>, decltype(greater)> open(greater);
  std::vector<double> distance(count, std::numeric_limits<double>::infinity());
  std::vector<size_t> parent(count, count);
  distance[start] = 0;
  open.push({heuristic(start), 0, start});
  const int steps[8][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1},
    {1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
  while (!open.empty()) {
    if (result.expanded % 64 == 0) {
      if (canceled && canceled()) {result.status = SearchStatus::Canceled; return result;}
      if (std::chrono::steady_clock::now() >= deadline) {
        result.status = SearchStatus::TimedOut; return result;
      }
    }
    const auto current = open.top(); open.pop();
    if (current.g > distance[current.cell]) {continue;}  // Stale queue entry.
    ++result.expanded;
    if (current.cell == goal) {
      result.status = SearchStatus::Success;
      result.cost = current.g;
      for (size_t cell = goal; ; cell = parent[cell]) {
        result.cells.push_back(cell);
        if (cell == start) {break;}
      }
      std::reverse(result.cells.begin(), result.cells.end());
      return result;
    }
    const int x = current.cell % grid.width, y = current.cell / grid.width;
    for (const auto & step : steps) {
      const int nx = x + step[0], ny = y + step[1];
      if (nx < 0 || ny < 0 || nx >= static_cast<int>(grid.width) ||
        ny >= static_cast<int>(grid.height)) {continue;}
      const size_t next = static_cast<size_t>(ny) * grid.width + nx;
      if (!traversable(grid.costs[next], options.allow_unknown)) {continue;}
      const bool diagonal = step[0] && step[1];
      // Both side cells must be traversable: never squeeze between blocked corners.
      if (diagonal && (!traversable(grid.costs[y * grid.width + nx], options.allow_unknown) ||
        !traversable(grid.costs[ny * grid.width + x], options.allow_unknown))) {continue;}
      const double edge = (diagonal ? std::sqrt(2.0) : 1.0) *
        (1.0 + options.cost_weight * (penalty(current.cell) + penalty(next)) / 2.0);
      const double candidate = current.g + edge;
      if (candidate < distance[next]) {
        distance[next] = candidate;
        parent[next] = current.cell;
        open.push({candidate + heuristic(next), candidate, next});
      }
    }
  }
  return result;
}
}  // namespace courier_navigation
