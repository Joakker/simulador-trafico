
#include "RandomCityGenerator.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <random>
#include <stdexcept>
#include <unordered_set>

namespace {
struct PairHash {
  std::size_t operator()(const std::pair<std::size_t, std::size_t> &p) const {
    return std::hash<std::size_t>{}(p.first) ^
           (std::hash<std::size_t>{}(p.second) << 1);
  }
};
} // namespace

RandomCityGenerator::RandomCityGenerator() : m_rng(std::random_device{}()) {}

RandomCityGenerator::RandomCityGenerator(unsigned int seed) : m_rng(seed) {}

double RandomCityGenerator::distance(double x1, double y1, double x2,
                                     double y2) {
  const double dx = x2 - x1;
  const double dy = y2 - y1;

  return std::sqrt(dx * dx + dy * dy);
}

Graph RandomCityGenerator::generateGrid(std::size_t width, std::size_t height,
                                        double spacing) const {
  if (width == 0 || height == 0) {
    throw std::invalid_argument("Grid dimensions must be greater than zero.");
  }

  Graph graph;

  for (std::size_t y = 0; y < height; ++y) {
    for (std::size_t x = 0; x < width; ++x) {
      graph.addNode(static_cast<double>(x) * spacing,
                    static_cast<double>(y) * spacing);
    }
  }

  auto index = [width](std::size_t x, std::size_t y) { return y * width + x; };

  for (std::size_t y = 0; y < height; ++y) {
    for (std::size_t x = 0; x < width; ++x) {
      const std::size_t current = index(x, y);

      if (x + 1 < width) {
        graph.addUndirectedEdge(current, index(x + 1, y), spacing);
      }

      if (y + 1 < height) {
        graph.addUndirectedEdge(current, index(x, y + 1), spacing);
      }
    }
  }

  return graph;
}

Graph RandomCityGenerator::generateCity(std::size_t width, std::size_t height,
                                        double diagonalProbability) const {
  Graph graph = generateGrid(width, height);

  std::uniform_real_distribution<double> probability(0.0, 1.0);

  auto index = [width](std::size_t x, std::size_t y) { return y * width + x; };

  const double diagonalCost = std::sqrt(2.0);

  for (std::size_t y = 0; y < height; ++y) {
    for (std::size_t x = 0; x < width; ++x) {
      const std::size_t current = index(x, y);

      if (x + 1 < width && y + 1 < height &&
          probability(m_rng) < diagonalProbability) {
        graph.addUndirectedEdge(current, index(x + 1, y + 1), diagonalCost);
      }

      if (x > 0 && y + 1 < height && probability(m_rng) < diagonalProbability) {
        graph.addUndirectedEdge(current, index(x - 1, y + 1), diagonalCost);
      }
    }
  }

  return graph;
}

Graph RandomCityGenerator::generateRandom(std::size_t nodes,
                                          std::size_t averageDegree) const {
  if (nodes < 2) {
    throw std::invalid_argument("At least two nodes are required.");
  }

  Graph graph;

  std::uniform_real_distribution<double> coordDistribution(0.0, 10000.0);

  for (std::size_t i = 0; i < nodes; ++i) {
    graph.addNode(coordDistribution(m_rng), coordDistribution(m_rng));
  }

  std::unordered_set<std::pair<std::size_t, std::size_t>, PairHash>
      existingEdges;

  auto addUniqueEdge = [&](std::size_t a, std::size_t b) {
    if (a == b)
      return;

    const auto key = std::minmax(a, b);

    if (existingEdges.find(key) != existingEdges.end())
      return;

    existingEdges.insert(key);

    const Node &nodeA = graph.getNode(a);

    const Node &nodeB = graph.getNode(b);

    const double cost = distance(nodeA.x, nodeA.y, nodeB.x, nodeB.y);

    graph.addUndirectedEdge(a, b, cost);
  };

  /*
   * Fase 1:
   * Crear un árbol generador aleatorio.
   *
   * Garantiza conectividad.
   */
  for (std::size_t i = 1; i < nodes; ++i) {
    std::uniform_int_distribution<std::size_t> parentDistribution(0, i - 1);

    addUniqueEdge(i, parentDistribution(m_rng));
  }

  /*
   * Fase 2:
   * Añadir aristas extra para alcanzar
   * el grado promedio deseado.
   */
  const std::size_t targetUndirectedEdges = (nodes * averageDegree) / 2;

  std::uniform_int_distribution<std::size_t> nodeDistribution(0, nodes - 1);

  while (existingEdges.size() < targetUndirectedEdges) {
    const std::size_t a = nodeDistribution(m_rng);

    const std::size_t b = nodeDistribution(m_rng);

    addUniqueEdge(a, b);
  }

  return graph;
}
