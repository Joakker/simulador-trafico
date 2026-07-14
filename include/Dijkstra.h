#ifndef TRAFFIC_SIMULATOR_DIJKSTRA_H
#define TRAFFIC_SIMULATOR_DIJKSTRA_H

#include <cstddef>
#include <string>
#include <vector>

#include "Pathfinder.h"

class Graph;

/**
 * @brief Implementación del algoritmo de Dijkstra.
 *
 * Encuentra el camino de costo mínimo entre dos nodos
 * utilizando una cola de prioridad (min-heap).
 *
 * Complejidad:
 *
 *      O(E log V)
 *
 * donde:
 *      V = número de nodos
 *      E = número de aristas
 */
class Dijkstra final : public Pathfinder {
public:
  Dijkstra();

  ~Dijkstra() override = default;

  /**
   * @brief Calcula el camino más corto entre dos nodos.
   *
   * @param graph Grafo de búsqueda.
   * @param source Nodo origen.
   * @param destination Nodo destino.
   *
   * @return Vector con la secuencia completa del camino.
   *         Si no existe camino devuelve un vector vacío.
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
   * @brief Cantidad de nodos explorados durante
   * la última ejecución.
   */
  [[nodiscard]]
  std::size_t visitedNodes() const override;

  /**
   * @brief Costo del último camino encontrado.
   */
  [[nodiscard]]
  double pathCost() const override;

  /**
   * @brief Reinicia las estadísticas.
   */
  void resetStatistics() override;

private:
  /// Número de nodos explorados.
  std::size_t m_visitedNodes;

  /// Costo total del camino encontrado.
  double m_pathCost;
};

#endif // TRAFFIC_SIMULATOR_DIJKSTRA_H
