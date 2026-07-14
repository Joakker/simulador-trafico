#ifndef TRAFFIC_SIMULATOR_EDGE_H
#define TRAFFIC_SIMULATOR_EDGE_H

#include <cstddef>

/**
 * @brief Representa una calle dirigida entre dos intersecciones.
 *
 * Cada arista conecta un nodo origen con un nodo destino y posee un
 * costo asociado (normalmente la distancia entre ambos nodos).
 *
 * El simulador utilizará este costo tanto para Dijkstra como para A*.
 */
struct Edge {
  /// Nodo destino.
  std::size_t destination;

  /// Longitud o costo de la arista.
  double cost;

  /**
   * @brief Constructor por defecto.
   */
  Edge() : destination(0), cost(1.0) {}

  /**
   * @brief Constructor.
   *
   * @param destination Nodo destino.
   * @param cost Distancia o costo.
   */
  Edge(std::size_t destination, double cost)
      : destination(destination), cost(cost) {}

  /**
   * @brief Compara dos aristas.
   *
   * Dos aristas son iguales si apuntan al mismo destino y tienen el
   * mismo costo.
   */
  [[nodiscard]]
  bool operator==(const Edge &other) const {
    return destination == other.destination && cost == other.cost;
  }

  /**
   * @brief Permite ordenar aristas por destino.
   *
   * Útil para mantener listas de adyacencia ordenadas.
   */
  [[nodiscard]]
  bool operator<(const Edge &other) const {
    return destination < other.destination;
  }
};

#endif // TRAFFIC_SIMULATOR_EDGE_H
