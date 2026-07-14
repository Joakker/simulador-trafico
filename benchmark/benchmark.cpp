#include <algorithm>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <omp.h>

#include "Car.h"
#include "Graph.h"
#include "RandomCityGenerator.h"
#include "Statistics.h"
#include "TrafficSimulator.h"

namespace {
struct BenchmarkAccumulator {
  double ticks = 0.0;
  double finishedCars = 0.0;
  double unfinishedCars = 0.0;
  double successfulMoves = 0.0;
  double blockedMoves = 0.0;
  double waitingTicks = 0.0;
  double routesCalculated = 0.0;
  double replannedRoutes = 0.0;
  double visitedNodes = 0.0;
  double visitedNodesPerRoute = 0.0;
  double pathCost = 0.0;
  double pathfindingTime = 0.0;
  double movementTime = 0.0;
  double totalTime = 0.0;
  double completedExecutions = 0.0;

  void add(const SimulationStatistics &statistics, std::size_t carCount) {
    ticks += static_cast<double>(statistics.ticks);

    finishedCars += static_cast<double>(statistics.finishedCars);

    unfinishedCars += static_cast<double>(statistics.unfinishedCars);

    successfulMoves += static_cast<double>(statistics.successfulMoves);

    blockedMoves += static_cast<double>(statistics.blockedMoves);

    waitingTicks += statistics.averageWaitingTicks(carCount);

    routesCalculated += static_cast<double>(statistics.routesCalculated);

    replannedRoutes += static_cast<double>(statistics.replannedRoutes);

    visitedNodes += static_cast<double>(statistics.pathfindingVisitedNodes);

    visitedNodesPerRoute += statistics.averageVisitedNodesPerRoute();

    pathCost += statistics.averagePlannedPathCost();

    pathfindingTime += statistics.pathfindingTimeSeconds;

    movementTime += statistics.movementTimeSeconds;

    totalTime += statistics.totalTimeSeconds;

    if (statistics.completed) {
      completedExecutions += 1.0;
    }
  }
};

[[nodiscard]]
std::vector<int> createThreadCounts() {
  const int maximumThreads = std::max(1, omp_get_max_threads());

  std::vector<int> threadCounts;

  for (int threads = 1; threads <= maximumThreads; threads *= 2) {
    threadCounts.push_back(threads);

    /*
     * Evita overflow cuando maximumThreads es muy grande.
     */
    if (threads > maximumThreads / 2) {
      break;
    }
  }

  if (threadCounts.back() != maximumThreads) {
    threadCounts.push_back(maximumThreads);
  }

  return threadCounts;
}

[[nodiscard]]
std::vector<Car> createCars(std::size_t carCount, std::size_t nodeCount,
                            unsigned int seed) {
  if (carCount > nodeCount) {
    throw std::invalid_argument(
        "No puede haber mas autos que nodos iniciales.");
  }

  std::mt19937 randomGenerator(seed);

  std::vector<std::size_t> availableNodes(nodeCount);

  std::iota(availableNodes.begin(), availableNodes.end(),
            static_cast<std::size_t>(0));

  std::shuffle(availableNodes.begin(), availableNodes.end(), randomGenerator);

  std::uniform_int_distribution<std::size_t> destinationDistribution(
      0, nodeCount - 1);

  std::vector<Car> cars;
  cars.reserve(carCount);

  for (std::size_t carId = 0; carId < carCount; ++carId) {
    const std::size_t start = availableNodes[carId];

    std::size_t destination = destinationDistribution(randomGenerator);

    while (destination == start) {
      destination = destinationDistribution(randomGenerator);
    }

    cars.emplace_back(carId, start, destination);
  }

  return cars;
}

[[nodiscard]]
BenchmarkRecord createRecord(const std::string &scenario, const Graph &graph,
                             std::size_t carCount, std::size_t repetitions,
                             RoutingAlgorithm algorithm, int threadCount,
                             const BenchmarkAccumulator &accumulator) {
  const double divisor = static_cast<double>(repetitions);

  BenchmarkRecord record;

  record.scenario = scenario;
  record.graphNodes = graph.nodeCount();
  record.graphEdges = graph.edgeCount();
  record.carCount = carCount;
  record.repetitions = repetitions;
  record.algorithm = algorithm;
  record.threadCount = threadCount;

  record.averageTicks = accumulator.ticks / divisor;

  record.averageFinishedCars = accumulator.finishedCars / divisor;

  record.averageUnfinishedCars = accumulator.unfinishedCars / divisor;

  record.completionRate = accumulator.completedExecutions / divisor;

  record.averageSuccessfulMoves = accumulator.successfulMoves / divisor;

  record.averageBlockedMoves = accumulator.blockedMoves / divisor;

  record.averageWaitingTicks = accumulator.waitingTicks / divisor;

  record.averageRoutesCalculated = accumulator.routesCalculated / divisor;

  record.averageReplannedRoutes = accumulator.replannedRoutes / divisor;

  record.averageVisitedNodes = accumulator.visitedNodes / divisor;

  record.averageVisitedNodesPerRoute =
      accumulator.visitedNodesPerRoute / divisor;

  record.averagePathCost = accumulator.pathCost / divisor;

  record.averagePathfindingTimeSeconds = accumulator.pathfindingTime / divisor;

  record.averageMovementTimeSeconds = accumulator.movementTime / divisor;

  record.averageTotalTimeSeconds = accumulator.totalTime / divisor;

  return record;
}

[[nodiscard]]
std::size_t parseSizeArgument(const char *value,
                              const std::string &argumentName) {
  const unsigned long long parsed = std::stoull(value);

  if (parsed == 0ULL) {
    throw std::invalid_argument(argumentName + " debe ser mayor que cero.");
  }

  return static_cast<std::size_t>(parsed);
}
} // namespace

int main(int argc, char **argv) {
  try {
    std::size_t width = 100;
    std::size_t height = 100;
    std::size_t carCount = 2000;
    std::size_t repetitions = 3;

    /*
     * Uso:
     *
     * Benchmark [ancho] [alto] [autos] [repeticiones]
     */
    if (argc >= 2) {
      width = parseSizeArgument(argv[1], "ancho");
    }

    if (argc >= 3) {
      height = parseSizeArgument(argv[2], "alto");
    }

    if (argc >= 4) {
      carCount = parseSizeArgument(argv[3], "autos");
    }

    if (argc >= 5) {
      repetitions = parseSizeArgument(argv[4], "repeticiones");
    }

    const std::size_t nodeCount = width * height;

    if (carCount > nodeCount) {
      throw std::invalid_argument("La cantidad de autos no puede superar "
                                  "la cantidad de nodos.");
    }

    const std::string scenario = std::to_string(width) + "x" +
                                 std::to_string(height) + "_" +
                                 std::to_string(carCount) + "_cars";

    std::cout << "=========================================\n"
              << " Benchmark del simulador de trafico\n"
              << "=========================================\n"
              << "Escenario     : " << scenario << '\n'
              << "Repeticiones  : " << repetitions << '\n'
              << "Hilos maximos : " << omp_get_max_threads() << '\n'
              << "Generando ciudad...\n";

    RandomCityGenerator cityGenerator(20260713U);

    std::cout << "Ciudad generada:\n";

    Graph graph = cityGenerator.generateCity(width, height, 0.15);

    const std::vector<Car> initialCars =
        createCars(carCount, graph.nodeCount(), 918273U);

    const std::vector<int> threadCounts = createThreadCounts();

    const std::vector<RoutingAlgorithm> algorithms = {
        RoutingAlgorithm::Dijkstra, RoutingAlgorithm::AStar};

    std::vector<BenchmarkRecord> records;

    records.reserve(algorithms.size() * threadCounts.size());

    for (const RoutingAlgorithm algorithm : algorithms) {
      for (const int threadCount : threadCounts) {
        std::cout << "\nEjecutando "
                  << StatisticsWriter::algorithmName(algorithm) << " con "
                  << threadCount << " hilo(s)...\n";

        BenchmarkAccumulator accumulator;

        for (std::size_t repetition = 0; repetition < repetitions;
             ++repetition) {
          SimulationConfig config;

          config.threadCount = threadCount;

          config.maxTicks =
              std::max(static_cast<std::size_t>(1000), graph.nodeCount() * 4);

          config.conflictPolicy = ConflictPolicy::LongestWaiting;

          config.allowMoveIntoVacatedNodes = true;

          config.validateAfterEachTick = false;

          config.replanAfterWaitingTicks = 0;

          config.periodicReplanInterval = 0;

          TrafficSimulator simulator(graph, initialCars, algorithm, config);

          const SimulationStatistics result = simulator.run();

          accumulator.add(result, carCount);

          std::cout << "  Repeticion " << (repetition + 1) << "/" << repetitions
                    << ": " << std::fixed << std::setprecision(6)
                    << result.totalTimeSeconds << " s, " << result.finishedCars
                    << "/" << carCount << " autos finalizados\n";
        }

        records.push_back(createRecord(scenario, graph, carCount, repetitions,
                                       algorithm, threadCount, accumulator));
      }
    }

    StatisticsWriter::calculateParallelMetrics(records);

    StatisticsWriter::printSummary(records);

    const std::string outputFile = "results/benchmark.csv";

    StatisticsWriter::writeCsv(outputFile, records);

    std::cout << "\nResultados exportados a: " << outputFile << '\n';

    return 0;
  } catch (const std::exception &exception) {
    std::cerr << "Error: " << exception.what() << '\n';

    return 1;
  }
}
