#include "Statistics.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <utility>

void StatisticsWriter::calculateParallelMetrics(
    std::vector<BenchmarkRecord> &records) {
  /*
   * La clave combina escenario y algoritmo para evitar utilizar
   * como referencia el tiempo de otro escenario.
   */
  using BaselineKey = std::pair<std::string, RoutingAlgorithm>;

  std::map<BaselineKey, double> baselines;

  for (const BenchmarkRecord &record : records) {
    if (record.threadCount == 1) {
      baselines[{record.scenario, record.algorithm}] =
          record.averageTotalTimeSeconds;
    }
  }

  for (BenchmarkRecord &record : records) {
    const BaselineKey key = {record.scenario, record.algorithm};

    const auto baselineIterator = baselines.find(key);

    if (baselineIterator == baselines.end()) {
      record.speedup = 0.0;
      record.parallelEfficiency = 0.0;
      continue;
    }

    const double baselineTime = baselineIterator->second;

    if (baselineTime <= 0.0 || record.averageTotalTimeSeconds <= 0.0 ||
        record.threadCount <= 0) {
      record.speedup = 0.0;
      record.parallelEfficiency = 0.0;
      continue;
    }

    record.speedup = baselineTime / record.averageTotalTimeSeconds;

    record.parallelEfficiency =
        record.speedup / static_cast<double>(record.threadCount);
  }
}

void StatisticsWriter::writeCsv(const std::string &filename,
                                const std::vector<BenchmarkRecord> &records) {
  const std::filesystem::path outputPath(filename);

  if (outputPath.has_parent_path()) {
    std::filesystem::create_directories(outputPath.parent_path());
  }

  std::ofstream output(filename);

  if (!output) {
    throw std::runtime_error(
        "StatisticsWriter: no se pudo crear el archivo CSV.");
  }

  output << "scenario,"
         << "algorithm,"
         << "threads,"
         << "repetitions,"
         << "nodes,"
         << "edges,"
         << "cars,"
         << "average_ticks,"
         << "average_finished_cars,"
         << "average_unfinished_cars,"
         << "completion_rate,"
         << "average_successful_moves,"
         << "average_blocked_moves,"
         << "average_waiting_ticks,"
         << "average_routes_calculated,"
         << "average_replanned_routes,"
         << "average_visited_nodes,"
         << "average_visited_nodes_per_route,"
         << "average_path_cost,"
         << "pathfinding_time_seconds,"
         << "movement_time_seconds,"
         << "total_time_seconds,"
         << "speedup,"
         << "parallel_efficiency\n";

  output << std::fixed << std::setprecision(8);

  for (const BenchmarkRecord &record : records) {
    output << record.scenario << ',' << algorithmName(record.algorithm) << ','
           << record.threadCount << ',' << record.repetitions << ','
           << record.graphNodes << ',' << record.graphEdges << ','
           << record.carCount << ',' << record.averageTicks << ','
           << record.averageFinishedCars << ',' << record.averageUnfinishedCars
           << ',' << record.completionRate << ','
           << record.averageSuccessfulMoves << ',' << record.averageBlockedMoves
           << ',' << record.averageWaitingTicks << ','
           << record.averageRoutesCalculated << ','
           << record.averageReplannedRoutes << ',' << record.averageVisitedNodes
           << ',' << record.averageVisitedNodesPerRoute << ','
           << record.averagePathCost << ','
           << record.averagePathfindingTimeSeconds << ','
           << record.averageMovementTimeSeconds << ','
           << record.averageTotalTimeSeconds << ',' << record.speedup << ','
           << record.parallelEfficiency << '\n';
  }
}

void StatisticsWriter::printSummary(
    const std::vector<BenchmarkRecord> &records) {
  std::cout << '\n'
            << std::left << std::setw(12) << "Algoritmo" << std::right
            << std::setw(9) << "Hilos" << std::setw(14) << "Tiempo (s)"
            << std::setw(12) << "Speedup" << std::setw(14) << "Eficiencia"
            << std::setw(14) << "Visitados" << std::setw(14) << "Finalizados"
            << '\n';

  std::cout << std::string(89, '-') << '\n';

  for (const BenchmarkRecord &record : records) {
    std::cout << std::left << std::setw(12) << algorithmName(record.algorithm)

              << std::right << std::setw(9) << record.threadCount

              << std::setw(14) << std::fixed << std::setprecision(6)
              << record.averageTotalTimeSeconds

              << std::setw(12) << std::setprecision(3) << record.speedup

              << std::setw(13) << std::setprecision(2)
              << record.parallelEfficiency * 100.0 << "%"

              << std::setw(14) << std::setprecision(0)
              << record.averageVisitedNodesPerRoute

              << std::setw(14) << record.averageFinishedCars

              << '\n';
  }
}

std::string StatisticsWriter::algorithmName(RoutingAlgorithm algorithm) {
  switch (algorithm) {
  case RoutingAlgorithm::Dijkstra:
    return "Dijkstra";

  case RoutingAlgorithm::AStar:
    return "AStar";
  }

  return "Unknown";
}
