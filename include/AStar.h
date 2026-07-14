#ifndef TRAFFIC_SIMULATOR_ASTAR_H
#define TRAFFIC_SIMULATOR_ASTAR_H

#include <cstddef>
#include <string>
#include <vector>

#include "Pathfinder.h"

class Graph;
struct Node;

/**
 * @brief Implementación del algoritmo A*.
 *
 * A* utiliza una heurística admisible para reducir la cantidad
 * de nodos explorados respecto a Dijkstra.
 *
 * f(n) = g(n) + h(n)
 *
 * donde:
 *      g(n): costo acumulado desde el origen
 *      h(n): heurística (distancia euclidiana)
 */
class AStar final : public Pathfinder {
public:
  AStar();

  ~AStar() override = default;

  /**
   * @brief Calcula el camino entre dos nodos utilizando A*.
   *
   * @param graph Grafo sobre el cual buscar.
   * @param source Nodo inicial.
   * @param destination Nodo destino.
   *
   * @return Camino encontrado o vector vacío si no existe.
   */
  [[nodiscard]]
  Path findPath(const Graph &graph, std::size_t source,
                std::size_t destination) override;

  /**
   * @brief Nombre del algoritmo.
   */
  [[nodiscard]]
  std::string name() const override;

  /**
   * @brief Cantidad de nodos explorados.
   */
  [[nodiscard]]
  std::size_t visitedNodes() const override;

  /**
   * @brief Costo del último camino encontrado.
   */
  [[nodiscard]]
  double pathCost() const override;

  /**
   * @brief Reinicia las estadísticas internas.
   */
  void resetStatistics() override;

private:
  /**
   * @brief Heurística entre dos nodos.
   *
   * Se utiliza la distancia euclidiana.
   */
  [[nodiscard]]
  double heuristic(const Graph &graph, std::size_t current,
                   std::size_t goal) const;

private:
  /// Estadísticas de la última búsqueda.
  std::size_t m_visitedNodes;

  double m_pathCost;
};

#endif // TRAFFIC_SIMULATOR_ASTAR_H
