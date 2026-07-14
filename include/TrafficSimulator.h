#ifndef TRAFFIC_SIMULATOR_TRAFFIC_SIMULATOR_H
#define TRAFFIC_SIMULATOR_TRAFFIC_SIMULATOR_H

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Car.h"
#include "Graph.h"

/**
 * @brief Algoritmo utilizado para calcular las rutas.
 */
enum class RoutingAlgorithm { Dijkstra, AStar };

/**
 * @brief Política utilizada cuando varios autos quieren entrar
 *        a la misma intersección.
 */
enum class ConflictPolicy {
  /**
   * El auto con menor identificador tiene prioridad.
   */
  LowestCarId,

  /**
   * El auto que lleva más ticks esperando tiene prioridad.
   *
   * En caso de empate se utiliza el menor identificador.
   */
  LongestWaiting
};

/**
 * @brief Configuración general del simulador.
 */
struct SimulationConfig {
  /**
   * Número máximo de ticks permitidos.
   *
   * Evita simulaciones infinitas por bloqueos o congestión extrema.
   */
  std::size_t maxTicks = 100000;

  /**
   * Cantidad de hilos OpenMP.
   *
   * El valor 0 permite que OpenMP seleccione automáticamente
   * el número de hilos.
   */
  int threadCount = 0;

  /**
   * Cantidad de ticks que un auto puede permanecer detenido antes
   * de volver a calcular su ruta.
   *
   * El valor 0 desactiva la replanificación por espera.
   */
  std::size_t replanAfterWaitingTicks = 0;

  /**
   * Cada cuántos ticks se recalculan todas las rutas.
   *
   * El valor 0 desactiva la replanificación periódica.
   */
  std::size_t periodicReplanInterval = 0;

  /**
   * Política de resolución de conflictos.
   */
  ConflictPolicy conflictPolicy = ConflictPolicy::LongestWaiting;

  /**
   * Permite que un auto entre a una intersección cuyo ocupante
   * también abandonará el nodo durante el mismo tick.
   *
   * Esto representa movimientos simultáneos y mejora el flujo
   * vehicular en cadenas de autos.
   */
  bool allowMoveIntoVacatedNodes = true;

  /**
   * Si está activado, se validará la ocupación completa del grafo
   * después de cada tick.
   *
   * Es útil durante el desarrollo, pero puede reducir el rendimiento
   * en simulaciones grandes.
   */
  bool validateAfterEachTick = false;
};

/**
 * @brief Estadísticas acumuladas de una simulación.
 */
struct SimulationStatistics {
  /**
   * Número total de ticks ejecutados.
   */
  std::size_t ticks = 0;

  /**
   * Cantidad de autos que llegaron a su destino.
   */
  std::size_t finishedCars = 0;

  /**
   * Cantidad de autos que no alcanzaron su destino.
   */
  std::size_t unfinishedCars = 0;

  /**
   * Cantidad total de movimientos realizados.
   */
  std::size_t successfulMoves = 0;

  /**
   * Cantidad de propuestas rechazadas por conflictos
   * u ocupación del nodo objetivo.
   */
  std::size_t blockedMoves = 0;

  /**
   * Suma de todos los ticks de espera de todos los autos.
   */
  std::size_t totalWaitingTicks = 0;

  /**
   * Cantidad de rutas calculadas.
   */
  std::size_t routesCalculated = 0;

  /**
   * Cantidad de replanificaciones realizadas.
   */
  std::size_t replannedRoutes = 0;

  /**
   * Número acumulado de nodos explorados por el algoritmo
   * de búsqueda.
   */
  std::size_t pathfindingVisitedNodes = 0;

  /**
   * Suma de los costos de todas las rutas calculadas.
   */
  double totalPlannedPathCost = 0.0;

  /**
   * Tiempo utilizado en planificación de rutas, en segundos.
   */
  double pathfindingTimeSeconds = 0.0;

  /**
   * Tiempo utilizado exclusivamente en los ticks de movimiento,
   * en segundos.
   */
  double movementTimeSeconds = 0.0;

  /**
   * Tiempo total de ejecución del simulador, en segundos.
   */
  double totalTimeSeconds = 0.0;

  /**
   * Indica si todos los autos terminaron antes de alcanzar
   * el límite de ticks.
   */
  bool completed = false;

  /**
   * Calcula el promedio de espera por auto.
   */
  [[nodiscard]]
  double averageWaitingTicks(std::size_t carCount) const {
    if (carCount == 0) {
      return 0.0;
    }

    return static_cast<double>(totalWaitingTicks) /
           static_cast<double>(carCount);
  }

  /**
   * Calcula el promedio de nodos explorados por búsqueda.
   */
  [[nodiscard]]
  double averageVisitedNodesPerRoute() const {
    if (routesCalculated == 0) {
      return 0.0;
    }

    return static_cast<double>(pathfindingVisitedNodes) /
           static_cast<double>(routesCalculated);
  }

  /**
   * Calcula el promedio de costo de las rutas.
   */
  [[nodiscard]]
  double averagePlannedPathCost() const {
    if (routesCalculated == 0) {
      return 0.0;
    }

    return totalPlannedPathCost / static_cast<double>(routesCalculated);
  }
};

/**
 * @brief Simulador de tráfico basado en movimientos discretos por ticks.
 *
 * Cada tick se divide en las siguientes fases:
 *
 * 1. Replanificación opcional de rutas.
 * 2. Propuesta paralela del siguiente movimiento de cada auto.
 * 3. Resolución sincronizada de conflictos.
 * 4. Aplicación simultánea de los movimientos aprobados.
 * 5. Actualización de estadísticas.
 *
 * El grafo y los autos son propiedad del simulador.
 */
class TrafficSimulator {
public:
  /**
   * @brief Construye un simulador.
   *
   * @param graph Grafo que representa la ciudad.
   * @param cars Autos que participarán en la simulación.
   * @param algorithm Algoritmo de búsqueda de caminos.
   * @param config Configuración del simulador.
   */
  TrafficSimulator(Graph graph, std::vector<Car> cars,
                   RoutingAlgorithm algorithm, SimulationConfig config = {});

  /**
   * @brief Inicializa la ocupación del grafo y calcula las rutas
   *        iniciales.
   *
   * Debe ejecutarse antes de llamar a run() o tick().
   */
  void initialize();

  /**
   * @brief Ejecuta la simulación completa.
   *
   * La simulación termina cuando:
   *
   * - todos los autos llegan a destino; o
   * - se alcanza config.maxTicks.
   *
   * @return Estadísticas finales.
   */
  [[nodiscard]]
  SimulationStatistics run();

  /**
   * @brief Ejecuta un único tick.
   *
   * @return true si todavía quedan autos en movimiento;
   *         false si todos terminaron.
   */
  bool tick();

  /**
   * @brief Calcula o recalcula las rutas de todos los autos activos.
   *
   * La planificación se distribuye entre los hilos mediante OpenMP.
   */
  void planAllRoutes();

  /**
   * @brief Reinicia completamente la simulación.
   *
   * Libera la ocupación del grafo, reinicia el estado de los autos
   * y elimina las estadísticas acumuladas.
   */
  void reset();

  /**
   * @brief Devuelve el grafo de solo lectura.
   */
  [[nodiscard]]
  const Graph &graph() const noexcept;

  /**
   * @brief Devuelve el grafo modificable.
   */
  [[nodiscard]]
  Graph &graph() noexcept;

  /**
   * @brief Devuelve los autos de solo lectura.
   */
  [[nodiscard]]
  const std::vector<Car> &cars() const noexcept;

  /**
   * @brief Devuelve los autos modificables.
   */
  [[nodiscard]]
  std::vector<Car> &cars() noexcept;

  /**
   * @brief Devuelve las estadísticas actuales.
   */
  [[nodiscard]]
  const SimulationStatistics &statistics() const noexcept;

  /**
   * @brief Devuelve el algoritmo configurado.
   */
  [[nodiscard]]
  RoutingAlgorithm routingAlgorithm() const noexcept;

  /**
   * @brief Indica si todos los autos llegaron a su destino.
   */
  [[nodiscard]]
  bool allCarsFinished() const noexcept;

  /**
   * @brief Devuelve la cantidad de autos que aún no terminan.
   */
  [[nodiscard]]
  std::size_t activeCarCount() const noexcept;

private:
  /**
   * @brief Valida la configuración, el grafo y los autos.
   */
  void validateInput() const;

  /**
   * @brief Coloca cada auto en su nodo inicial.
   */
  void initializeOccupancy();

  /**
   * @brief Calcula una ruta para un auto específico.
   *
   * Esta función crea una instancia local del algoritmo para evitar
   * condiciones de carrera sobre las estadísticas internas de
   * Dijkstra y A*.
   */
  void planRouteForCar(std::size_t carIndex, bool isReplanning);

  /**
   * @brief Determina qué autos deben recalcular su ruta.
   */
  void replanRoutesIfNecessary();

  /**
   * @brief Genera en paralelo una propuesta de movimiento
   *        para cada auto.
   */
  void generateMoveProposals();

  /**
   * @brief Selecciona un ganador cuando varios autos solicitan
   *        la misma intersección.
   */
  void resolveTargetConflicts();

  /**
   * @brief Resuelve dependencias entre movimientos.
   *
   * Permite movimientos simultáneos como:
   *
   * A -> B
   * B -> C
   * C -> D
   *
   * siempre que no se produzca más de un auto por nodo.
   */
  void resolveMovementDependencies();

  /**
   * @brief Aplica los movimientos aprobados.
   */
  void commitApprovedMoves();

  /**
   * @brief Actualiza los contadores de espera de los autos bloqueados.
   */
  void updateWaitingCars();

  /**
   * @brief Comprueba que cada nodo contenga como máximo un auto
   *        y que la ocupación coincida con la posición de los autos.
   */
  void validateOccupancy() const;

  /**
   * @brief Compara dos autos según la política de prioridad.
   *
   * @return true si lhs tiene prioridad sobre rhs.
   */
  [[nodiscard]]
  bool hasPriority(std::size_t lhsCarIndex, std::size_t rhsCarIndex) const;

private:
  Graph m_graph;

  std::vector<Car> m_cars;

  RoutingAlgorithm m_algorithm;

  SimulationConfig m_config;

  SimulationStatistics m_statistics;

  /**
   * Nodo solicitado por cada auto.
   *
   * El valor es igual al nodo actual cuando el auto no propone
   * movimiento.
   */
  std::vector<std::size_t> m_proposedNodes;

  /**
   * Indica si el auto posee una propuesta válida.
   *
   * Se utiliza uint8_t en lugar de vector<bool> para evitar su
   * representación compacta problemática en accesos paralelos.
   */
  std::vector<std::uint8_t> m_hasProposal;

  /**
   * Indica si el auto ganó el conflicto por el nodo solicitado.
   */
  std::vector<std::uint8_t> m_wonTargetConflict;

  /**
   * Indica si el movimiento fue finalmente aprobado.
   */
  std::vector<std::uint8_t> m_moveApproved;

  /**
   * Índice del auto ganador para cada nodo.
   *
   * SIZE_MAX significa que ningún auto solicitó el nodo.
   */
  std::vector<std::size_t> m_targetWinner;

  /**
   * Posiciones iniciales utilizadas por reset().
   */
  std::vector<std::size_t> m_initialNodes;

  bool m_initialized = false;
};

#endif // TRAFFIC_SIMULATOR_TRAFFIC_SIMULATOR_H
