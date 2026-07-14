# Simulador de tráfico

Este proyecto implementa un simulador microscópico de tráfico sobre un grafo de gran escala utilizando C++20 y OpenMP. La ciudad se representa mediante miles de nodos, donde cada nodo corresponde a una intersección y cada arista representa una calle con un costo asociado, generalmente determinado por su distancia.

Los vehículos deben desplazarse desde una intersección de origen hasta una intersección de destino. Para calcular sus rutas, el simulador incorpora los algoritmos Dijkstra y A*, permitiendo comparar su rendimiento, cantidad de nodos explorados y costo de los caminos encontrados.

La planificación de rutas se realiza en paralelo. Cada vehículo calcula o actualiza su camino de manera independiente mediante OpenMP. Posteriormente, la simulación avanza mediante pasos discretos denominados *ticks*. Durante cada tick, todos los vehículos proponen su siguiente movimiento, se sincronizan las propuestas y se resuelven los conflictos antes de aplicar los movimientos de forma simultánea.

Cada intersección puede contener como máximo un vehículo. Cuando varios vehículos intentan ingresar al mismo nodo, el simulador selecciona un único ganador mediante una política configurable, como dar prioridad al vehículo con menor identificador o al que lleva más tiempo esperando.

La resolución de movimientos también permite procesar cadenas e intercambios simultáneos. Por ejemplo, un vehículo puede ingresar a una intersección ocupada si el vehículo que se encuentra en ella abandona el nodo durante el mismo tick. De esta manera, se modela un flujo vehicular sincronizado sin violar la restricción de ocupación exclusiva de las intersecciones.

El proyecto incluye generación de ciudades en forma de grilla, grafos aleatorios conectados, simulaciones con miles de vehículos, estadísticas de congestión y herramientas de benchmark. Los resultados pueden exportarse a archivos CSV para analizar el tiempo de ejecución, el *speedup*, la eficiencia paralela, el número de nodos explorados, los movimientos bloqueados y la cantidad de vehículos que alcanzan su destino.

## Características principales

* Implementación en C++20.
* Paralelización mediante OpenMP.
* Representación de la ciudad mediante grafos dirigidos o bidireccionales.
* Generación de ciudades tipo grilla y grafos aleatorios conectados.
* Algoritmos de búsqueda Dijkstra y A*.
* Planificación paralela de rutas para múltiples vehículos.
* Simulación sincronizada por ticks.
* Una única ocupación vehicular por intersección.
* Resolución determinista de conflictos.
* Soporte para cadenas, intercambios y ciclos de movimientos simultáneos.
* Replanificación opcional de rutas.
* Medición de congestión y tiempos de espera.
* Benchmarks con diferentes cantidades de hilos.
* Exportación de resultados en formato CSV.

## Objetivo del proyecto

El objetivo principal es analizar el comportamiento de Dijkstra y A* en un escenario de planificación de rutas masiva, evaluando tanto la eficiencia de cada algoritmo como el impacto de la paralelización mediante OpenMP.

La comparación considera el tiempo de planificación, el tiempo total de simulación, la cantidad de nodos explorados, el número de movimientos bloqueados, los ticks necesarios para completar la simulación, el *speedup* y la eficiencia obtenida al utilizar múltiples hilos.

## Cómo se compila

Los programas resultantes se encuentran en `build/Release`. Para simular el tráfico se utiliza el programa `Benchmark` en esa carpeta.

En windows

```powershell
./Compile.bat
```

En *nix

```bash
./build.sh
```