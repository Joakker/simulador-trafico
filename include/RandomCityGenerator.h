
#ifndef TRAFFIC_SIMULATOR_RANDOM_CITY_GENERATOR_H
#define TRAFFIC_SIMULATOR_RANDOM_CITY_GENERATOR_H

#include <cstddef>
#include <random>

#include "Graph.h"

/**
 * @brief Generador de ciudades.
 *
 * Produce grafos válidos para las simulaciones de tráfico.
 */
class RandomCityGenerator {
public:
  RandomCityGenerator();

  explicit RandomCityGenerator(unsigned int seed);

  /**
   * @brief Genera una ciudad en forma de grilla.
   *
   * width × height nodos.
   */
  Graph generateGrid(std::size_t width, std::size_t height,
                     double spacing = 1.0) const;

  /**
   * @brief Genera un grafo aleatorio conectado.
   *
   * @param nodes Número de intersecciones.
   * @param averageDegree Número promedio de calles por nodo.
   */
  Graph generateRandom(std::size_t nodes, std::size_t averageDegree) const;

  /**
   * @brief Genera una ciudad tipo Manhattan con algunas diagonales.
   *
   * @param width Número de columnas.
   * @param height Número de filas.
   * @param diagonalProbability Probabilidad de agregar diagonales.
   */
  Graph generateCity(std::size_t width, std::size_t height,
                     double diagonalProbability = 0.15) const;

private:
  mutable std::mt19937 m_rng;

  /**
   * @brief Distancia euclidiana entre dos puntos.
   */
  static double distance(double x1, double y1, double x2, double y2);
};

#endif
