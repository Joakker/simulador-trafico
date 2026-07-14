#include "AStar.h"

#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

#include "Graph.h"
#include "Node.h"

namespace {
/**
 * @brief Elemento almacenado en la cola de prioridad de A*.
 *
 * fScore corresponde a:
 *
 *     f(n) = g(n) + h(n)
 */
struct QueueNode {
  std::size_t node;
  double fScore;

  [[nodiscard]]
  bool operator>(const QueueNode &other) const {
    return fScore > other.fScore;
  }
};
} // namespace

AStar::AStar() : m_visitedNodes(0), m_pathCost(0.0) {}

std::string AStar::name() const { return "A*"; }

std::size_t AStar::visitedNodes() const { return m_visitedNodes; }

double AStar::pathCost() const { return m_pathCost; }

void AStar::resetStatistics() {
  m_visitedNodes = 0;
  m_pathCost = 0.0;
}

double AStar::heuristic(const Graph &graph, std::size_t current,
                        std::size_t goal) const {
  const Node &currentNode = graph.getNode(current);
  const Node &goalNode = graph.getNode(goal);

  const double dx = goalNode.x - currentNode.x;
  const double dy = goalNode.y - currentNode.y;

  return std::sqrt(dx * dx + dy * dy);
}

Path AStar::findPath(const Graph &graph, std::size_t source,
                     std::size_t destination) {
  resetStatistics();

  if (!graph.isValidNode(source)) {
    throw std::out_of_range("AStar: invalid source node.");
  }

  if (!graph.isValidNode(destination)) {
    throw std::out_of_range("AStar: invalid destination node.");
  }

  /*
   * El camino trivial contiene solamente el nodo de origen.
   */
  if (source == destination) {
    m_visitedNodes = 1;
    m_pathCost = 0.0;

    return {source};
  }

  const std::size_t nodeCount = graph.nodeCount();

  constexpr std::size_t INVALID_NODE = std::numeric_limits<std::size_t>::max();

  const double infinity = std::numeric_limits<double>::infinity();

  /*
   * gScore[n]:
   * costo mínimo conocido desde el origen hasta n.
   */
  std::vector<double> gScore(nodeCount, infinity);

  /*
   * fScore[n]:
   * costo estimado total pasando por n.
   *
   * fScore[n] = gScore[n] + heuristic(n, destination)
   */
  std::vector<double> fScore(nodeCount, infinity);

  /*
   * Predecesores utilizados para reconstruir el camino.
   */
  Path previous(nodeCount, INVALID_NODE);
  /*
   * Indica si un nodo ya fue expandido definitivamente.
   */

  std::vector<bool> closedSet(nodeCount, false);

  std::priority_queue<QueueNode, std::vector<QueueNode>,
                      std::greater<QueueNode>>
      openSet;

  gScore[source] = 0.0;

  fScore[source] = heuristic(graph, source, destination);

  openSet.push({source, fScore[source]});

  while (!openSet.empty()) {
    const QueueNode queueEntry = openSet.top();
    openSet.pop();

    const std::size_t current = queueEntry.node;

    /*
     * Ignorar entradas antiguas de la cola.
     *
     * Cuando se encuentra una ruta mejor hacia un nodo, se agrega
     * una nueva entrada a la priority_queue. La entrada anterior
     * permanece dentro de ella, por lo que debe descartarse.
     */
    if (queueEntry.fScore > fScore[current]) {
      continue;
    }

    if (closedSet[current]) {
      continue;
    }

    closedSet[current] = true;
    ++m_visitedNodes;

    if (current == destination) {
      m_pathCost = gScore[destination];

      return reconstructPath(previous, source, destination);
    }

    const Node &currentNode = graph.getNode(current);

    for (const Edge &edge : currentNode.neighbors) {
      if (!graph.isValidNode(edge.destination)) {
        throw std::runtime_error(
            "AStar: graph contains an edge with an invalid "
            "destination node.");
      }

      if (edge.cost < 0.0) {
        throw std::runtime_error("AStar does not support negative edge costs.");
      }

      /*
       * Un nodo cerrado no necesita volver a evaluarse mientras
       * la heurística sea consistente.
       *
       * La distancia euclidiana es consistente cuando los costos
       * de las aristas representan distancias geométricas.
       */
      if (closedSet[edge.destination]) {
        continue;
      }

      const double tentativeGScore = gScore[current] + edge.cost;

      if (tentativeGScore < gScore[edge.destination]) {
        previous[edge.destination] = current;

        gScore[edge.destination] = tentativeGScore;

        fScore[edge.destination] =
            tentativeGScore + heuristic(graph, edge.destination, destination);

        openSet.push({edge.destination, fScore[edge.destination]});
      }
    }
  }

  /*
   * No existe un camino entre source y destination.
   */
  m_pathCost = 0.0;

  return {};
}
