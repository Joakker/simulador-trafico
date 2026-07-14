#include "TrafficSimulator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "AStar.h"
#include "Dijkstra.h"

namespace {
using Clock = std::chrono::steady_clock;

constexpr std::size_t INVALID_INDEX = std::numeric_limits<std::size_t>::max();

[[nodiscard]]
double elapsedSeconds(const Clock::time_point &start,
                      const Clock::time_point &end) {
  return std::chrono::duration<double>(end - start).count();
}
} // namespace

TrafficSimulator::TrafficSimulator(Graph graph, std::vector<Car> cars,
                                   RoutingAlgorithm algorithm,
                                   SimulationConfig config)
    : m_graph(std::move(graph)), m_cars(std::move(cars)),
      m_algorithm(algorithm), m_config(config) {
  m_initialNodes.reserve(m_cars.size());

  for (const Car &car : m_cars) {
    m_initialNodes.push_back(car.currentNode);
  }

  m_proposedNodes.resize(m_cars.size(), 0);
  m_hasProposal.resize(m_cars.size(), 0);
  m_wonTargetConflict.resize(m_cars.size(), 0);
  m_moveApproved.resize(m_cars.size(), 0);

  m_targetWinner.resize(m_graph.nodeCount(), INVALID_INDEX);
}

void TrafficSimulator::initialize() {
  validateInput();

  m_graph.clearOccupancy();
  m_statistics = {};

  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    Car &car = m_cars[i];

    car.currentNode = m_initialNodes[i];
    car.clearPath();
    car.waitingTicks = 0;
    car.finished = car.currentNode == car.destinationNode;
  }

  std::fill(m_proposedNodes.begin(), m_proposedNodes.end(), 0);

  std::fill(m_hasProposal.begin(), m_hasProposal.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_wonTargetConflict.begin(), m_wonTargetConflict.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_moveApproved.begin(), m_moveApproved.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_targetWinner.begin(), m_targetWinner.end(), INVALID_INDEX);

  initializeOccupancy();

  m_statistics.finishedCars = m_cars.size() - activeCarCount();

  m_statistics.unfinishedCars = activeCarCount();

  /*
   * Se marca como inicializado antes de planificar para permitir
   * que planAllRoutes() sea utilizado también como operación pública.
   */
  m_initialized = true;

  planAllRoutes();

  if (m_config.validateAfterEachTick) {
    validateOccupancy();
  }

  m_statistics.completed = allCarsFinished();
}

SimulationStatistics TrafficSimulator::run() {
  const Clock::time_point totalStart = Clock::now();

  if (!m_initialized) {
    initialize();
  }

  while (!allCarsFinished() && m_statistics.ticks < m_config.maxTicks) {
    tick();
  }

  m_statistics.finishedCars = m_cars.size() - activeCarCount();

  m_statistics.unfinishedCars = activeCarCount();

  m_statistics.completed = allCarsFinished();

  const Clock::time_point totalEnd = Clock::now();

  m_statistics.totalTimeSeconds = elapsedSeconds(totalStart, totalEnd);

  return m_statistics;
}

bool TrafficSimulator::tick() {
  if (!m_initialized) {
    initialize();
  }

  if (allCarsFinished()) {
    m_statistics.completed = true;
    return false;
  }

  if (m_statistics.ticks >= m_config.maxTicks) {
    return false;
  }

  /*
   * La replanificación se mide separadamente del tiempo dedicado
   * exclusivamente al movimiento.
   */
  replanRoutesIfNecessary();

  const Clock::time_point movementStart = Clock::now();

  generateMoveProposals();
  resolveTargetConflicts();
  resolveMovementDependencies();
  commitApprovedMoves();
  updateWaitingCars();

  ++m_statistics.ticks;

  if (m_config.validateAfterEachTick) {
    validateOccupancy();
  }

  const Clock::time_point movementEnd = Clock::now();

  m_statistics.movementTimeSeconds +=
      elapsedSeconds(movementStart, movementEnd);

  m_statistics.finishedCars = m_cars.size() - activeCarCount();

  m_statistics.unfinishedCars = activeCarCount();

  m_statistics.completed = allCarsFinished();

  return !m_statistics.completed;
}

void TrafficSimulator::planAllRoutes() {
  const Clock::time_point start = Clock::now();

  const std::int64_t carCount = static_cast<std::int64_t>(m_cars.size());

  if (m_config.threadCount > 0) {
#pragma omp parallel for schedule(dynamic) num_threads(m_config.threadCount)
    for (std::int64_t rawIndex = 0; rawIndex < carCount; ++rawIndex) {
      const std::size_t carIndex = static_cast<std::size_t>(rawIndex);

      if (!m_cars[carIndex].finished) {
        planRouteForCar(carIndex, false);
      }
    }
  } else {
#pragma omp parallel for schedule(dynamic)
    for (std::int64_t rawIndex = 0; rawIndex < carCount; ++rawIndex) {
      const std::size_t carIndex = static_cast<std::size_t>(rawIndex);

      if (!m_cars[carIndex].finished) {
        planRouteForCar(carIndex, false);
      }
    }
  }

  const Clock::time_point end = Clock::now();

  m_statistics.pathfindingTimeSeconds += elapsedSeconds(start, end);
}

void TrafficSimulator::reset() {
  m_graph.clearOccupancy();
  m_statistics = {};

  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    Car &car = m_cars[i];

    car.currentNode = m_initialNodes[i];
    car.clearPath();
    car.waitingTicks = 0;
    car.finished = false;
  }

  std::fill(m_proposedNodes.begin(), m_proposedNodes.end(), 0);

  std::fill(m_hasProposal.begin(), m_hasProposal.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_wonTargetConflict.begin(), m_wonTargetConflict.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_moveApproved.begin(), m_moveApproved.end(),
            static_cast<std::uint8_t>(0));

  std::fill(m_targetWinner.begin(), m_targetWinner.end(), INVALID_INDEX);

  m_initialized = false;
}

const Graph &TrafficSimulator::graph() const noexcept { return m_graph; }

Graph &TrafficSimulator::graph() noexcept { return m_graph; }

const std::vector<Car> &TrafficSimulator::cars() const noexcept {
  return m_cars;
}

std::vector<Car> &TrafficSimulator::cars() noexcept { return m_cars; }

const SimulationStatistics &TrafficSimulator::statistics() const noexcept {
  return m_statistics;
}

RoutingAlgorithm TrafficSimulator::routingAlgorithm() const noexcept {
  return m_algorithm;
}

bool TrafficSimulator::allCarsFinished() const noexcept {
  return std::all_of(m_cars.begin(), m_cars.end(),
                     [](const Car &car) { return car.finished; });
}

std::size_t TrafficSimulator::activeCarCount() const noexcept {
  return static_cast<std::size_t>(
      std::count_if(m_cars.begin(), m_cars.end(),
                    [](const Car &car) { return !car.finished; }));
}

void TrafficSimulator::validateInput() const {
  if (m_config.threadCount < 0) {
    throw std::invalid_argument(
        "TrafficSimulator: threadCount cannot be negative.");
  }

  if (m_graph.nodeCount() == 0 && !m_cars.empty()) {
    throw std::invalid_argument(
        "TrafficSimulator: a simulation with cars requires "
        "a non-empty graph.");
  }

  std::unordered_set<std::size_t> carIds;
  std::unordered_set<std::size_t> initialNodes;

  carIds.reserve(m_cars.size());
  initialNodes.reserve(m_cars.size());

  for (const Car &car : m_cars) {
    if (!m_graph.isValidNode(car.currentNode)) {
      throw std::out_of_range("TrafficSimulator: a car has an invalid "
                              "initial node.");
    }

    if (!m_graph.isValidNode(car.destinationNode)) {
      throw std::out_of_range("TrafficSimulator: a car has an invalid "
                              "destination node.");
    }

    if (car.id > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
      throw std::invalid_argument(
          "TrafficSimulator: car identifiers must fit "
          "inside an int because Node::occupiedBy uses int.");
    }

    if (!carIds.insert(car.id).second) {
      throw std::invalid_argument(
          "TrafficSimulator: duplicated car identifier.");
    }

    if (!initialNodes.insert(car.currentNode).second) {
      throw std::invalid_argument("TrafficSimulator: two cars cannot begin "
                                  "in the same intersection.");
    }
  }

  for (const Node &node : m_graph.getNodes()) {
    for (const Edge &edge : node.neighbors) {
      if (!m_graph.isValidNode(edge.destination)) {
        throw std::runtime_error("TrafficSimulator: the graph contains an edge "
                                 "with an invalid destination.");
      }

      if (!std::isfinite(edge.cost) || edge.cost < 0.0) {
        throw std::runtime_error("TrafficSimulator: edge costs must be finite "
                                 "and non-negative.");
      }
    }
  }
}

void TrafficSimulator::initializeOccupancy() {
  m_graph.clearOccupancy();

  for (Car &car : m_cars) {
    if (car.currentNode == car.destinationNode) {
      /*
       * Un auto que ya se encuentra en el destino se considera
       * fuera de la red y no ocupa una intersección.
       */
      car.finished = true;
      continue;
    }

    Node &node = m_graph.getNode(car.currentNode);

    if (!node.isFree()) {
      throw std::runtime_error("TrafficSimulator: initial node occupied by "
                               "more than one car.");
    }

    node.occupy(static_cast<int>(car.id));
  }
}

void TrafficSimulator::planRouteForCar(std::size_t carIndex,
                                       bool isReplanning) {
  Car &car = m_cars.at(carIndex);

  if (car.finished) {
    return;
  }

  std::vector<std::size_t> path;
  std::size_t visitedNodes = 0;
  double pathCost = 0.0;

  if (m_algorithm == RoutingAlgorithm::Dijkstra) {
    Dijkstra pathfinder;

    path = pathfinder.findPath(m_graph, car.currentNode, car.destinationNode);

    visitedNodes = pathfinder.visitedNodes();

    pathCost = pathfinder.pathCost();
  } else {
    AStar pathfinder;

    path = pathfinder.findPath(m_graph, car.currentNode, car.destinationNode);

    visitedNodes = pathfinder.visitedNodes();

    pathCost = pathfinder.pathCost();
  }

  /*
   * Se valida que el algoritmo haya devuelto una ruta coherente.
   */
  if (!path.empty() &&
      (path.front() != car.currentNode || path.back() != car.destinationNode)) {
    path.clear();
    pathCost = 0.0;
  }

  car.path = std::move(path);

  /*
   * Dijkstra y A* devuelven una ruta que incluye el nodo de origen:
   *
   *     [origen, siguiente, ..., destino]
   *
   * Por eso el primer movimiento debe comenzar en el índice 1.
   */
  if (!car.path.empty() && car.path.front() == car.currentNode) {
    car.nextPathIndex = 1;
  } else {
    car.nextPathIndex = 0;
  }

  if (isReplanning) {
    /*
     * Reiniciar la espera evita recalcular la ruta en todos los
     * ticks posteriores al superar el umbral.
     */
    car.waitingTicks = 0;
  }

/*
 * Cada hilo modifica un auto diferente. Únicamente la acumulación
 * de estadísticas requiere sincronización.
 */
#pragma omp critical(traffic_pathfinding_statistics)
  {
    ++m_statistics.routesCalculated;

    m_statistics.pathfindingVisitedNodes += visitedNodes;

    m_statistics.totalPlannedPathCost += pathCost;

    if (isReplanning) {
      ++m_statistics.replannedRoutes;
    }
  }
}

void TrafficSimulator::replanRoutesIfNecessary() {
  const bool periodicReplan =
      m_config.periodicReplanInterval > 0 && m_statistics.ticks > 0 &&
      (m_statistics.ticks % m_config.periodicReplanInterval) == 0;

  std::vector<std::size_t> carsToReplan;
  carsToReplan.reserve(m_cars.size());

  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    const Car &car = m_cars[i];

    if (car.finished) {
      continue;
    }

    const bool waitingThresholdReached =
        m_config.replanAfterWaitingTicks > 0 &&
        car.waitingTicks >= m_config.replanAfterWaitingTicks;

    const bool routeExhausted = car.hasPath() &&
                                car.nextPathIndex >= car.path.size() &&
                                car.currentNode != car.destinationNode;

    if (periodicReplan || waitingThresholdReached || routeExhausted) {
      carsToReplan.push_back(i);
    }
  }

  if (carsToReplan.empty()) {
    return;
  }

  const Clock::time_point start = Clock::now();

  const std::int64_t replanCount =
      static_cast<std::int64_t>(carsToReplan.size());

  if (m_config.threadCount > 0) {
#pragma omp parallel for schedule(dynamic) num_threads(m_config.threadCount)
    for (std::int64_t rawIndex = 0; rawIndex < replanCount; ++rawIndex) {
      const std::size_t listIndex = static_cast<std::size_t>(rawIndex);

      planRouteForCar(carsToReplan[listIndex], true);
    }
  } else {
#pragma omp parallel for schedule(dynamic)
    for (std::int64_t rawIndex = 0; rawIndex < replanCount; ++rawIndex) {
      const std::size_t listIndex = static_cast<std::size_t>(rawIndex);

      planRouteForCar(carsToReplan[listIndex], true);
    }
  }

  const Clock::time_point end = Clock::now();

  m_statistics.pathfindingTimeSeconds += elapsedSeconds(start, end);
}

void TrafficSimulator::generateMoveProposals() {
  const std::int64_t carCount = static_cast<std::int64_t>(m_cars.size());

  if (m_config.threadCount > 0) {
#pragma omp parallel for schedule(static) num_threads(m_config.threadCount)
    for (std::int64_t rawIndex = 0; rawIndex < carCount; ++rawIndex) {
      const std::size_t i = static_cast<std::size_t>(rawIndex);

      const Car &car = m_cars[i];

      m_proposedNodes[i] = car.currentNode;
      m_hasProposal[i] = 0;
      m_wonTargetConflict[i] = 0;
      m_moveApproved[i] = 0;

      if (car.finished || !car.hasPath() ||
          car.nextPathIndex >= car.path.size()) {
        continue;
      }

      const std::size_t target = car.nextNode();

      if (target == car.currentNode || !m_graph.isValidNode(target)) {
        continue;
      }

      m_proposedNodes[i] = target;
      m_hasProposal[i] = 1;
    }
  } else {
#pragma omp parallel for schedule(static)
    for (std::int64_t rawIndex = 0; rawIndex < carCount; ++rawIndex) {
      const std::size_t i = static_cast<std::size_t>(rawIndex);

      const Car &car = m_cars[i];

      m_proposedNodes[i] = car.currentNode;
      m_hasProposal[i] = 0;
      m_wonTargetConflict[i] = 0;
      m_moveApproved[i] = 0;

      if (car.finished || !car.hasPath() ||
          car.nextPathIndex >= car.path.size()) {
        continue;
      }

      const std::size_t target = car.nextNode();

      if (target == car.currentNode || !m_graph.isValidNode(target)) {
        continue;
      }

      m_proposedNodes[i] = target;
      m_hasProposal[i] = 1;
    }
  }
}

void TrafficSimulator::resolveTargetConflicts() {
  std::fill(m_targetWinner.begin(), m_targetWinner.end(), INVALID_INDEX);

  std::fill(m_wonTargetConflict.begin(), m_wonTargetConflict.end(),
            static_cast<std::uint8_t>(0));

  /*
   * Cada auto presenta como máximo una propuesta.
   *
   * m_targetWinner[nodo] almacena el índice del auto que
   * ganó el derecho provisional de entrar a ese nodo.
   */
  for (std::size_t carIndex = 0; carIndex < m_cars.size(); ++carIndex) {
    if (m_hasProposal[carIndex] == 0) {
      continue;
    }

    const std::size_t targetNode = m_proposedNodes[carIndex];

    if (!m_graph.isValidNode(targetNode)) {
      throw std::runtime_error(
          "TrafficSimulator: propuesta hacia un nodo invalido.");
    }

    std::size_t &currentWinner = m_targetWinner[targetNode];

    /*
     * El primer solicitante se convierte inicialmente
     * en el ganador.
     */
    if (currentWinner == INVALID_INDEX) {
      currentWinner = carIndex;
      continue;
    }

    /*
     * Cuando hay varios solicitantes se aplica la política
     * de prioridad configurada.
     */
    if (hasPriority(carIndex, currentWinner)) {
      currentWinner = carIndex;
    }
  }

  /*
   * Marcar los autos que ganaron el conflicto por su destino.
   */
  for (std::size_t targetNode = 0; targetNode < m_targetWinner.size();
       ++targetNode) {
    const std::size_t winner = m_targetWinner[targetNode];

    if (winner != INVALID_INDEX) {
      m_wonTargetConflict[winner] = 1;
    }
  }
}

void TrafficSimulator::resolveMovementDependencies() {
  enum class MovementState : std::uint8_t {
    Unprocessed = 0,
    Visiting = 1,
    Approved = 2,
    Blocked = 3
  };

  std::vector<MovementState> state(m_cars.size(), MovementState::Unprocessed);

  std::fill(m_moveApproved.begin(), m_moveApproved.end(),
            static_cast<std::uint8_t>(0));

  /*
   * Node::occupiedBy contiene el ID público del auto,
   * pero los vectores del simulador utilizan índices.
   *
   * Este mapa permite convertir entre ambos.
   */
  std::unordered_map<int, std::size_t> carIndexById;
  carIndexById.reserve(m_cars.size());

  for (std::size_t carIndex = 0; carIndex < m_cars.size(); ++carIndex) {
    const int carId = static_cast<int>(m_cars[carIndex].id);

    const auto [iterator, inserted] = carIndexById.emplace(carId, carIndex);

    if (!inserted) {
      throw std::runtime_error(
          "TrafficSimulator: identificador de auto duplicado.");
    }
  }

  /*
   * Devuelve el auto del cual depende el movimiento.
   *
   * Casos:
   *
   * - target libre:
   *      dependencia válida y sin otro auto.
   *
   * - target ocupado por un auto que también se moverá:
   *      dependencia válida hacia ese auto.
   *
   * - target ocupado por un auto inmóvil:
   *      movimiento bloqueado.
   */
  auto getDependency = [&](std::size_t movingCarIndex,
                           std::size_t &dependencyIndex) -> bool {
    dependencyIndex = INVALID_INDEX;

    const std::size_t targetNode = m_proposedNodes[movingCarIndex];

    const Node &target = m_graph.getNode(targetNode);

    /*
     * El nodo ya está libre al comienzo del tick.
     */
    if (target.occupiedBy == -1) {
      return true;
    }

    /*
     * En este modo solamente se puede entrar a nodos
     * que estén libres antes de comenzar el tick.
     */
    if (!m_config.allowMoveIntoVacatedNodes) {
      return false;
    }

    const auto occupantIterator = carIndexById.find(target.occupiedBy);

    if (occupantIterator == carIndexById.end()) {
      throw std::runtime_error("TrafficSimulator: un nodo contiene un ID "
                               "de auto desconocido.");
    }

    const std::size_t occupantIndex = occupantIterator->second;

    /*
     * Un auto no debe solicitar el nodo que ya ocupa.
     */
    if (occupantIndex == movingCarIndex) {
      return false;
    }

    /*
     * El ocupante solo abandonará el nodo si:
     *
     * 1. presentó una propuesta;
     * 2. ganó el conflicto por su propio destino.
     */
    if (m_hasProposal[occupantIndex] == 0 ||
        m_wonTargetConflict[occupantIndex] == 0) {
      return false;
    }

    dependencyIndex = occupantIndex;
    return true;
  };

  /*
   * Evaluar solamente los autos que ganaron provisionalmente
   * el conflicto por el nodo objetivo.
   */
  for (std::size_t startCar = 0; startCar < m_cars.size(); ++startCar) {
    if (m_wonTargetConflict[startCar] == 0) {
      continue;
    }

    if (state[startCar] != MovementState::Unprocessed) {
      continue;
    }

    std::vector<std::size_t> dependencyChain;
    dependencyChain.reserve(16);

    std::size_t currentCar = startCar;
    bool chainApproved = false;

    while (true) {
      /*
       * La cadena llegó a un movimiento ya resuelto.
       */
      if (state[currentCar] == MovementState::Approved) {
        chainApproved = true;
        break;
      }

      if (state[currentCar] == MovementState::Blocked) {
        chainApproved = false;
        break;
      }

      /*
       * Se detectó un ciclo.
       *
       * Ejemplo:
       *
       * Auto 1: A -> B
       * Auto 2: B -> C
       * Auto 3: C -> A
       *
       * El ciclo es válido porque todos abandonan sus nodos
       * y todos los destinos tienen un solo ganador.
       */
      if (state[currentCar] == MovementState::Visiting) {
        chainApproved = true;
        break;
      }

      state[currentCar] = MovementState::Visiting;

      dependencyChain.push_back(currentCar);

      std::size_t dependencyIndex = INVALID_INDEX;

      const bool dependencyValid = getDependency(currentCar, dependencyIndex);

      /*
       * El nodo está ocupado por un auto que no puede salir.
       */
      if (!dependencyValid) {
        chainApproved = false;
        break;
      }

      /*
       * La cadena termina en una intersección libre.
       */
      if (dependencyIndex == INVALID_INDEX) {
        chainApproved = true;
        break;
      }

      currentCar = dependencyIndex;
    }

    const MovementState finalState =
        chainApproved ? MovementState::Approved : MovementState::Blocked;

    /*
     * Toda la cadena comparte el mismo resultado.
     *
     * Si el último auto puede moverse, todos avanzan.
     * Si uno queda bloqueado, se bloquean todos los anteriores.
     */
    for (const std::size_t carIndex : dependencyChain) {
      state[carIndex] = finalState;
    }
  }

  /*
   * Convertir los estados internos al vector que utiliza
   * commitApprovedMoves().
   */
  for (std::size_t carIndex = 0; carIndex < m_cars.size(); ++carIndex) {
    m_moveApproved[carIndex] = state[carIndex] == MovementState::Approved
                                   ? static_cast<std::uint8_t>(1)
                                   : static_cast<std::uint8_t>(0);
  }
}

void TrafficSimulator::commitApprovedMoves() {
  /*
   * Primera fase:
   * liberar todas las intersecciones de origen.
   *
   * Separar liberación y ocupación permite movimientos simultáneos,
   * intercambios y ciclos.
   */
  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    if (m_moveApproved[i] == 0) {
      continue;
    }

    Car &car = m_cars[i];

    Node &sourceNode = m_graph.getNode(car.currentNode);

    if (sourceNode.occupiedBy != static_cast<int>(car.id)) {
      throw std::runtime_error(
          "TrafficSimulator: source-node occupancy does not "
          "match the moving car.");
    }

    sourceNode.clear();
  }

  /*
   * Segunda fase:
   * actualizar el estado de cada auto.
   */
  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    if (m_moveApproved[i] == 0) {
      continue;
    }

    Car &car = m_cars[i];

    const std::size_t target = m_proposedNodes[i];

    car.currentNode = target;

    if (car.nextPathIndex < car.path.size() &&
        car.path[car.nextPathIndex] == target) {
      ++car.nextPathIndex;
    } else {
      /*
       * La propuesta siempre debería corresponder al siguiente
       * elemento de la ruta. Si no coincide, la ruta se invalida.
       */
      car.clearPath();
    }

    car.resetWaitingTime();

    ++m_statistics.successfulMoves;

    if (car.currentNode == car.destinationNode) {
      car.finished = true;
    }
  }

  /*
   * Tercera fase:
   * ocupar los nodos de destino de los autos que siguen activos.
   *
   * Los autos que alcanzan su destino salen de la red y no mantienen
   * bloqueada la intersección de llegada.
   */
  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    if (m_moveApproved[i] == 0) {
      continue;
    }

    Car &car = m_cars[i];

    if (car.finished) {
      continue;
    }

    Node &destinationNode = m_graph.getNode(car.currentNode);

    if (!destinationNode.isFree()) {
      throw std::runtime_error(
          "TrafficSimulator: simultaneous movement produced "
          "multiple cars in the same node.");
    }

    destinationNode.occupy(static_cast<int>(car.id));
  }
}

void TrafficSimulator::updateWaitingCars() {
  for (std::size_t i = 0; i < m_cars.size(); ++i) {
    Car &car = m_cars[i];

    if (car.finished) {
      continue;
    }

    if (m_moveApproved[i] != 0) {
      continue;
    }

    car.waitOneTick();
    ++m_statistics.totalWaitingTicks;

    if (m_hasProposal[i] != 0) {
      ++m_statistics.blockedMoves;
    }
  }
}

void TrafficSimulator::validateOccupancy() const {
  std::vector<int> expectedOccupancy(m_graph.nodeCount(), -1);

  for (const Car &car : m_cars) {
    if (car.finished) {
      continue;
    }

    if (!m_graph.isValidNode(car.currentNode)) {
      throw std::runtime_error("TrafficSimulator: active car is located in an "
                               "invalid node.");
    }

    int &expected = expectedOccupancy[car.currentNode];

    if (expected != -1) {
      throw std::runtime_error("TrafficSimulator: more than one active car is "
                               "located in the same node.");
    }

    expected = static_cast<int>(car.id);
  }

  for (std::size_t nodeIndex = 0; nodeIndex < m_graph.nodeCount();
       ++nodeIndex) {
    const int actual = m_graph.getNode(nodeIndex).occupiedBy;

    const int expected = expectedOccupancy[nodeIndex];

    if (actual != expected) {
      throw std::runtime_error("TrafficSimulator: graph occupancy and car "
                               "positions are inconsistent.");
    }
  }
}

bool TrafficSimulator::hasPriority(std::size_t lhsCarIndex,
                                   std::size_t rhsCarIndex) const {
  const Car &lhs = m_cars.at(lhsCarIndex);

  const Car &rhs = m_cars.at(rhsCarIndex);

  if (m_config.conflictPolicy == ConflictPolicy::LongestWaiting) {
    if (lhs.waitingTicks != rhs.waitingTicks) {
      return lhs.waitingTicks > rhs.waitingTicks;
    }
  }

  if (lhs.id != rhs.id) {
    return lhs.id < rhs.id;
  }

  return lhsCarIndex < rhsCarIndex;
}
