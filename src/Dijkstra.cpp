#include "Dijkstra.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>

#include "Graph.h"
#include "Node.h"

namespace {
constexpr std::size_t INVALID_NODE = std::numeric_limits<std::size_t>::max();

struct QueueNode {
  std::size_t node;
  double distance;

  bool operator>(const QueueNode &other) const {
    return distance > other.distance;
  }
};
} // namespace

Dijkstra::Dijkstra() : m_visitedNodes(0), m_pathCost(0.0) {}

std::string Dijkstra::name() const { return "Dijkstra"; }

std::size_t Dijkstra::visitedNodes() const { return m_visitedNodes; }

double Dijkstra::pathCost() const { return m_pathCost; }

void Dijkstra::resetStatistics() {
  m_visitedNodes = 0;
  m_pathCost = 0.0;
}

Path Dijkstra::findPath(const Graph &graph, std::size_t source,
                        std::size_t destination) {
  resetStatistics();

  if (!graph.isValidNode(source))
    throw std::out_of_range("Invalid source node.");

  if (!graph.isValidNode(destination))
    throw std::out_of_range("Invalid destination node.");

  const std::size_t nodeCount = graph.nodeCount();

  std::vector<double> distance(nodeCount,
                               std::numeric_limits<double>::infinity());

  Path previous(nodeCount, 18446744073709551615Ui64);

  std::vector<bool> visited(nodeCount, false);

  std::priority_queue<QueueNode, std::vector<QueueNode>,
                      std::greater<QueueNode>>
      openSet;

  distance[source] = 0.0;

  openSet.push({source, 0.0});

  while (!openSet.empty()) {
    QueueNode current = openSet.top();
    openSet.pop();

    if (visited[current.node]) {
      continue;
    }

    visited[current.node] = true;
    ++m_visitedNodes;

    if (current.node == destination) {
      break;
    }

    const Node &currentNode = graph.getNode(current.node);

    for (const Edge &edge : currentNode.neighbors) {
      if (visited[edge.destination]) {
        continue;
      }

      const double newDistance = distance[current.node] + edge.cost;

      if (newDistance < distance[edge.destination]) {
        distance[edge.destination] = newDistance;
        previous[edge.destination] = current.node;

        openSet.push({edge.destination, newDistance});
      }
    }
  }

  if (distance[destination] == std::numeric_limits<double>::infinity()) {
    return {};
  }

  m_pathCost = distance[destination];

  return reconstructPath(previous, source, destination);
}
