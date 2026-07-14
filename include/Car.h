#ifndef TRAFFIC_SIMULATOR_CAR_H
#define TRAFFIC_SIMULATOR_CAR_H

#include <cstddef>
#include <vector>

/**
 * @brief Representa un vehículo dentro de la simulación.
 *
 * Cada vehículo conoce su posición actual, su destino y la
 * ruta calculada mediante Dijkstra o A*.
 */
struct Car {
  /// Identificador del vehículo.
  std::size_t id;

  /// Nodo donde se encuentra actualmente.
  std::size_t currentNode;

  /// Nodo objetivo.
  std::size_t destinationNode;

  /// Ruta calculada.
  std::vector<std::size_t> path;

  /// Índice del siguiente nodo de la ruta.
  std::size_t nextPathIndex;

  /// Cantidad de ticks esperando.
  std::size_t waitingTicks;

  /// Simulación finalizada.
  bool finished;

  /**
   * @brief Constructor por defecto.
   */
  Car()
      : id(0), currentNode(0), destinationNode(0), nextPathIndex(0),
        waitingTicks(0), finished(false) {}

  /**
   * @brief Constructor.
   */
  Car(std::size_t id, std::size_t start, std::size_t destination)
      : id(id), currentNode(start), destinationNode(destination),
        nextPathIndex(0), waitingTicks(0), finished(false) {}

  /**
   * @brief Indica si el vehículo posee una ruta válida.
   */
  [[nodiscard]]
  bool hasPath() const {
    return !path.empty();
  }

  /**
   * @brief Reinicia la ruta.
   */
  void clearPath() {
    path.clear();
    nextPathIndex = 0;
  }

  /**
   * @brief Devuelve el siguiente nodo de la ruta.
   *
   * Si la ruta terminó, devuelve el nodo actual.
   */
  [[nodiscard]]
  std::size_t nextNode() const {
    if (nextPathIndex >= path.size())
      return currentNode;

    return path[nextPathIndex];
  }

  /**
   * @brief Avanza un paso dentro de la ruta.
   */
  void advance() {
    if (nextPathIndex < path.size()) {
      currentNode = path[nextPathIndex];
      ++nextPathIndex;

      if (currentNode == destinationNode) {
        finished = true;
      }
    }
  }

  /**
   * @brief Indica si el vehículo alcanzó su destino.
   */
  [[nodiscard]]
  bool reachedDestination() const {
    return finished;
  }

  /**
   * @brief Incrementa el contador de espera.
   */
  void waitOneTick() { ++waitingTicks; }

  /**
   * @brief Reinicia el contador de espera tras un movimiento.
   */
  void resetWaitingTime() { waitingTicks = 0; }
};

#endif // TRAFFIC_SIMULATOR_CAR_H
