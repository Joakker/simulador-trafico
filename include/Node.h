#ifndef TRAFFIC_SIMULATOR_NODE_H
#define TRAFFIC_SIMULATOR_NODE_H

#include <cstddef>
#include <vector>

#include "Edge.h"

/**
 * @brief Representa una intersección dentro de la ciudad.
 *
 * Cada nodo puede contener únicamente un vehículo a la vez.
 * Las coordenadas (x,y) se utilizan por A* como heurística.
 */
struct Node {
  /// Identificador único del nodo.
  std::size_t id;

  /// Posición en el mapa.
  double x;
  double y;

  /// Lista de calles salientes.
  std::vector<Edge> neighbors;

  /**
   * @brief Vehículo que ocupa actualmente el nodo.
   *
   * -1 = libre
   * >=0 = id del vehículo
   */
  int occupiedBy;

  /**
   * @brief Constructor por defecto.
   */
  Node() : id(0), x(0.0), y(0.0), occupiedBy(-1) {}

  /**
   * @brief Constructor.
   */
  Node(std::size_t id, double x, double y)
      : id(id), x(x), y(y), occupiedBy(-1) {}

  /**
   * @brief Agrega una calle saliente.
   *
   * @param destination Nodo destino.
   * @param cost Longitud/costo de la calle.
   */
  void addEdge(std::size_t destination, double cost) {
    neighbors.emplace_back(destination, cost);
  }

  /**
   * @brief Indica si la intersección está libre.
   */
  [[nodiscard]]
  bool isFree() const {
    return occupiedBy == -1;
  }

  /**
   * @brief Libera la intersección.
   */
  void clear() { occupiedBy = -1; }

  /**
   * @brief Ocupa la intersección.
   */
  void occupy(int vehicleId) { occupiedBy = vehicleId; }
};

#endif // TRAFFIC_SIMULATOR_NODE_H
