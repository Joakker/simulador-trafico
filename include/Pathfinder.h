#ifndef TRAFFIC_SIMULATOR_PATHFINDER_H
#define TRAFFIC_SIMULATOR_PATHFINDER_H

#include <cstddef>
#include <string>
#include <vector>

class Graph;

using Path = std::vector<std::size_t>;

/**
 * @brief Interfaz abstracta para algoritmos de búsqueda de caminos.
 *
 * Cualquier algoritmo (Dijkstra, A*, BFS, Bellman-Ford, etc.)
 * debe implementar esta interfaz para ser utilizado por el
 * simulador de tráfico.
 */
class Pathfinder {
public:
  virtual ~Pathfinder() = default;

  /**
   * @brief Calcula la ruta más corta entre dos nodos.
   *
   * @param graph Grafo sobre el cual se realiza la búsqueda.
   * @param source Nodo de inicio.
   * @param destination Nodo objetivo.
   *
   * @return Vector con la secuencia de nodos desde source
   *         hasta destination (ambos inclusive).
   *
   *         Si no existe camino devuelve un vector vacío.
   */
  [[nodiscard]]
  virtual Path findPath(const Graph &graph, std::size_t source,
                        std::size_t destination) = 0;

  /**
   * @brief Devuelve el nombre del algoritmo.
   *
   * Ejemplos:
   * - "Dijkstra"
   * - "A*"
   */
  [[nodiscard]]
  virtual std::string name() const = 0;

  /**
   * @brief Cantidad de nodos explorados durante la última búsqueda.
   *
   * Se utiliza para benchmarks y comparación de algoritmos.
   */
  [[nodiscard]]
  virtual std::size_t visitedNodes() const = 0;

  /**
   * @brief Longitud total del último camino encontrado.
   *
   * Si no existe camino devuelve 0.
   */
  [[nodiscard]]
  virtual double pathCost() const = 0;

  /**
   * @brief Reinicia las estadísticas internas del algoritmo.
   */
  virtual void resetStatistics() = 0;

protected:
  Path reconstructPath(const Path &previous, std::size_t source,
                       std::size_t destination) const;
};

#endif // TRAFFIC_SIMULATOR_PATHFINDER_H
