
#include <chrono>
#include <iomanip>
#include <iostream>

#include "Graph.h"
#include "RandomCityGenerator.h"

int main() {
  using Clock = std::chrono::high_resolution_clock;

  constexpr std::size_t WIDTH = 100;
  constexpr std::size_t HEIGHT = 100;
  constexpr double DIAGONAL_PROBABILITY = 0.20;

  RandomCityGenerator generator;

  auto start = Clock::now();

  Graph city = generator.generateCity(WIDTH, HEIGHT, DIAGONAL_PROBABILITY);

  auto end = Clock::now();

  auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

  std::cout << "Ciudad generada correctamente\n\n";

  std::cout << "Dimensiones          : " << WIDTH << " x " << HEIGHT << '\n';

  std::cout << "Numero de nodos      : " << city.nodeCount() << '\n';

  std::cout << "Numero de aristas    : " << city.edgeCount() << '\n';

  std::cout << "Tiempo de generacion : " << elapsed.count() << " ms\n\n";

  //--------------------------------------------------
  // Mostrar algunos nodos
  //--------------------------------------------------

  constexpr std::size_t SAMPLE = 10;

  std::cout << "Primeros " << SAMPLE << " nodos\n\n";

  for (std::size_t i = 0; i < SAMPLE && i < city.nodeCount(); ++i) {
    const Node &node = city.getNode(i);

    std::cout << "Nodo " << std::setw(5) << node.id

              << "   Pos=(" << std::setw(6) << node.x

              << ", "

              << std::setw(6) << node.y

              << ")"

              << "   Vecinos=" << node.neighbors.size()

              << '\n';
  }

  //--------------------------------------------------
  // Estadísticas
  //--------------------------------------------------

  std::size_t minDegree = std::numeric_limits<std::size_t>::max();

  std::size_t maxDegree = 0;

  double averageDegree = 0.0;

  for (const Node &node : city.getNodes()) {
    const std::size_t degree = node.neighbors.size();

    minDegree = std::min(minDegree, degree);

    maxDegree = std::max(maxDegree, degree);

    averageDegree += degree;
  }

  averageDegree /= static_cast<double>(city.nodeCount());

  std::cout << "\n";

  std::cout << "Grado minimo         : " << minDegree << '\n';

  std::cout << "Grado maximo         : " << maxDegree << '\n';

  std::cout << "Grado promedio       : " << std::fixed << std::setprecision(2)
            << averageDegree << '\n';

  //--------------------------------------------------
  // Verificación básica
  //--------------------------------------------------

  bool valid = true;

  for (const Node &node : city.getNodes()) {
    for (const Edge &edge : node.neighbors) {
      if (!city.isValidNode(edge.destination)) {
        valid = false;
        break;
      }
    }

    if (!valid)
      break;
  }

  std::cout << "\n";

  if (valid) {
    std::cout << "Verificacion del grafo: OK\n";
  } else {
    std::cout << "Verificacion del grafo: ERROR\n";
  }

  std::cout << "\n";

  return 0;
}
