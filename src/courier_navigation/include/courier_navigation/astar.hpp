#ifndef COURIER_NAVIGATION__ASTAR_HPP_
#define COURIER_NAVIGATION__ASTAR_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace courier_navigation
{
struct Grid
{
  unsigned width;
  unsigned height;
  std::vector<uint8_t> costs;  // Nav2: free 0, inscribed 253, lethal 254, unknown 255.
};
struct SearchOptions
{
  bool allow_unknown{false};
  double cost_weight{2.0};
  double max_time{1.0};  // Wall-clock seconds.
};
enum class SearchStatus {Success, NoPath, Canceled, TimedOut};
struct SearchResult
{
  SearchStatus status{SearchStatus::NoPath};
  std::vector<size_t> cells;
  double cost{0.0};
  size_t expanded{0};
};
bool traversable(uint8_t cost, bool allow_unknown);
SearchResult astar(
  const Grid & grid, size_t start, size_t goal, const SearchOptions & options = {},
  const std::function<bool()> & canceled = {});
}  // namespace courier_navigation
#endif
