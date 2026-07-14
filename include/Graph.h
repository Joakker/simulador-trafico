
#ifndef TRAFFIC_SIMULATOR_GRAPH_H
#define TRAFFIC_SIMULATOR_GRAPH_H

#include <cstddef>
#include <stdexcept>
#include <vector>

#include "Node.h"

/**
 * @brief Grafo dirigido que representa la ciudad.
 *
 * Cada nodo corresponde a una intersección y cada arista a una calle.
 */
class Graph {
public:
  Graph() = default;

  explicit Graph(std::size_t nodeCount);

  /**
   * @brief Agrega un nuevo nodo.
   *
   * @param x Coordenada X.
   * @param y Coordenada Y.
   * @return ID asignado al nodo.
   */
  std::size_t addNode(double x, double y);

  /**
   * @brief Agrega una calle dirigida.
   */
  void addEdge(std::size_t source, std::size_t destination, double cost);

  /**
   * @brief Agrega una calle bidireccional.
   */
  void addUndirectedEdge(std::size_t nodeA, std::size_t nodeB, double cost);

  /**
   * @brief Acceso de solo lectura a un nodo.
   */
  [[nodiscard]]
  const Node &getNode(std::size_t id) const;

  /**
   * @brief Acceso modificable a un nodo.
   */
  Node &getNode(std::size_t id);

  /**
   * @brief Devuelve todos los nodos.
   */
  [[nodiscard]]
  const std::vector<Node> &getNodes() const;

  /**
   * @brief Número total de nodos.
   */
  [[nodiscard]]
  std::size_t nodeCount() const;

  /**
   * @brief Número total de aristas.
   */
  [[nodiscard]]
  std::size_t edgeCount() const;

  /**
   * @brief Elimina todas las ocupaciones.
   */
  void clearOccupancy();

  /**
   * @brief Verifica que un ID exista.
   */
  [[nodiscard]]
  bool isValidNode(std::size_t id) const;

private:
  std::vector<Node> m_nodes;

  std::size_t m_edgeCount = 0;
};

#endif