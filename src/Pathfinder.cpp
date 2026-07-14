#include "Pathfinder.h"

#include <algorithm>
#include <limits>

namespace {
constexpr std::size_t INVALID_NODE = std::numeric_limits<std::size_t>::max();
}

Path Pathfinder::reconstructPath(const Path &previous, std::size_t source,
                                 std::size_t destination) const {
  Path path;

  if (source >= previous.size() || destination >= previous.size()) {
    return path;
  }

  if (source == destination) {
    return {source};
  }

  if (previous[destination] == INVALID_NODE) {
    return path;
  }

  std::size_t current = destination;

  while (current != INVALID_NODE) {
    path.push_back(current);

    if (current == source) {
      break;
    }

    current = previous[current];
  }

  if (path.empty() || path.back() != source) {
    return {};
  }

  std::reverse(path.begin(), path.end());

  return path;
}