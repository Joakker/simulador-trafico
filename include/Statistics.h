
#ifndef TRAFFIC_SIMULATOR_STATISTICS_H
#define TRAFFIC_SIMULATOR_STATISTICS_H

#include <cstddef>
#include <string>
#include <vector>

#include "TrafficSimulator.h"

/**
 * @brief Resultado agregado de varias ejecuciones de un escenario.
 */
struct BenchmarkRecord {
  std::string scenario;

  std::size_t graphNodes = 0;
  std::size_t graphEdges = 0;
  std::size_t carCount = 0;
  std::size_t repetitions = 0;

  RoutingAlgorithm algorithm = RoutingAlgorithm::Dijkstra;

  int threadCount = 1;

  double averageTicks = 0.0;
  double averageFinishedCars = 0.0;
  double averageUnfinishedCars = 0.0;
  double completionRate = 0.0;

  double averageSuccessfulMoves = 0.0;
  double averageBlockedMoves = 0.0;
  double averageWaitingTicks = 0.0;

  double averageRoutesCalculated = 0.0;
  double averageReplannedRoutes = 0.0;
  double averageVisitedNodes = 0.0;
  double averageVisitedNodesPerRoute = 0.0;
  double averagePathCost = 0.0;

  double averagePathfindingTimeSeconds = 0.0;
  double averageMovementTimeSeconds = 0.0;
  double averageTotalTimeSeconds = 0.0;

  /**
   * Tiempo con un hilo dividido por el tiempo con N hilos.
   */
  double speedup = 1.0;

  /**
   * speedup / número de hilos.
   */
  double parallelEfficiency = 1.0;
};

/**
 * @brief Utilidades para presentar y exportar benchmarks.
 */
class StatisticsWriter {
public:
  /**
   * @brief Calcula speedup y eficiencia usando como referencia
   *        la ejecución de un hilo de cada algoritmo.
   */
  static void calculateParallelMetrics(std::vector<BenchmarkRecord> &records);

  /**
   * @brief Exporta los resultados a un archivo CSV.
   *
   * Crea automáticamente el directorio de destino.
   */
  static void writeCsv(const std::string &filename,
                       const std::vector<BenchmarkRecord> &records);

  /**
   * @brief Muestra una tabla resumida en la terminal.
   */
  static void printSummary(const std::vector<BenchmarkRecord> &records);

  /**
   * @brief Convierte el enum del algoritmo a texto.
   */
  [[nodiscard]]
  static std::string algorithmName(RoutingAlgorithm algorithm);
};

#endif // TRAFFIC_SIMULATOR_STATISTICS_H
