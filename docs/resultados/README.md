# Resultados del benchmark

Resultados del juez sobre los 27 escenarios del benchmark: veredictos, tiempo, memoria, calidad de las rutas y comparación entre técnicas. Los datos completos están en:

- [`results.csv`](results.csv): una fila por escenario y algoritmo;
- [`ranking.csv`](ranking.csv): el ranking por categoría;
- [`escenarios.csv`](escenarios.csv): una fila por escenario, con su grafo de navegación y su red de recarga.

Las entradas son los escenarios versionados en `data/generated/` y `data/adversarial/`.

## Entorno

- Intel Core i5-10400F a 2,90 GHz, 16 GB de RAM, Windows 10.
- g++ 16.2.0 (MSYS2, UCRT64), CMake 4.4, compilación Release (`-O3 -DNDEBUG`) enlazada estática.
- Los tiempos dependen del equipo y varían entre corridas; los costos y las recargas no. La memoria dinámica tampoco depende del equipo, pero sí de la biblioteca estándar del compilador.

## Cómo reproducirlo

1. Compilar en Release y abrir `./build/geodrone` desde la raíz del proyecto.
2. Elegir la opción 3 con los valores por defecto: usa `data/generated/` y los casos de `data/adversarial/`. Escribe los tres CSV y las rutas en `output/judge/`.

Para volver a crear los escenarios, la opción 1 con los valores por defecto genera los mismos archivos de `data/generated/` (5 semillas por categoría más `extreme_max`); se comprobó que son idénticos byte a byte.

## Conjunto evaluado

| Grupo | Casos | Clientes | Algoritmos por caso | Ejecuciones |
| --- | --- | --- | --- | --- |
| Small | 5 | 3–10 | 6 (incluye el exacto) | 30 |
| Medium | 5 | 19–33 | 5 | 25 |
| Large | 5 | 49–149 | 5 | 25 |
| Extreme | 5 + `extreme_max` | 400–629 y 1000 | 5 | 30 |
| Adversarial | 6 | 3–5 | 6 (incluye el exacto) | 36 |
| **Total** | **27** | | | **146** |

`extreme_max` es el peor caso permitido: todos los rangos de Extreme en su máximo (1000 clientes, 25 estaciones, 150 obstáculos).

## Veredictos

**146 OK, 0 WA, 0 TLE, 0 MLE.** Todas las rutas pasaron la verificación del juez (`docs/decisiones.md` §5): sin salir del área ni cruzar obstáculos, con batería suficiente en cada tramo, visitando a cada cliente una vez o excluyéndolo con motivo real, y con costo, recargas y orden coherentes con la trayectoria. Dos corridas seguidas dieron los mismos costos y recargas en las 146 rutas, y el mismo ranking.

## Tiempo y memoria

Peor caso de cada categoría. El tiempo es de reloj: preparación (grafo de misión y red de recarga) más resolución. La memoria es la dinámica que usó la ruta (`docs/decisiones.md` §5).

| Categoría | Peor tiempo | Límite | Peor memoria | Límite |
| --- | --- | --- | --- | --- |
| Small | 15,2 ms | 1 s | 0,02 MB | 256 MB |
| Medium | 3,5 ms | 2 s | 0,12 MB | 256 MB |
| Large | 70 ms | 3 s | 1,1 MB | 512 MB |
| Extreme (semillas 1–5) | 1,14 s | 5 s | 10,9 MB | 512 MB |
| Extreme (`extreme_max`) | 4,08 s | 5 s | 24,2 MB | 512 MB |
| Adversarial | 0,3 ms | 1 s | 0,01 MB | 256 MB |

En `extreme_max` la preparación tarda 2,22 s (44 % del límite). Las técnicas constructivas terminan en unos 2,23 s y la búsqueda iterada en 4,08 s, con sus 200 iteraciones completas. Los tiempos varían entre corridas: con el mismo código, la búsqueda iterada de `extreme_max` terminó entre 3,98 y 4,15 s.

## Ranking por categoría

Gap medio contra la mejor ruta del caso (con recargas). Orden: más casos OK, luego menor gap y, con empate, el nombre del algoritmo (el tiempo se informa pero no ordena, para que el ranking sea reproducible). En Small y en los adversariales la mejor ruta es la del exacto, así que ahí el gap es la distancia al óptimo; en las demás categorías compara técnicas entre sí.

| Posición | Small | Medium | Large | Extreme |
| --- | --- | --- | --- | --- |
| 1 | branch and bound 0 % | búsqueda iterada 0 % | búsqueda iterada 0 % | búsqueda iterada 0 % |
| 2 | búsqueda iterada 1,52 % | 2-aprox. + 2-opt 5,81 % | 2-aprox. + 2-opt 12,40 % | vecino + 2-opt 8,82 % |
| 3 | vecino + 2-opt 8,64 % | vecino + 2-opt 10,09 % | vecino + 2-opt 13,16 % | 2-aprox. + 2-opt 9,68 % |
| 4 | 2-aprox. + 2-opt 12,62 % | vecino 22,86 % | vecino 24,42 % | vecino 20,76 % |
| 5 | vecino 13,19 % | 2-aproximación 29,92 % | 2-aproximación 35,66 % | 2-aproximación 33,69 % |
| 6 | 2-aproximación 20,60 % | — | — | — |

Tiempo medio de la búsqueda iterada: 0,59 ms en Small, 2,8 ms en Medium, 39 ms en Large y 1,31 s en Extreme (contando `extreme_max`). El exacto tarda en promedio 7,9 ms en Small.

En los adversariales el exacto y la búsqueda iterada empatan con gap 0 y las demás técnicas con 2,88 %, todo por `adv_unreachable_battery` (hallazgo 2). Los empates se ordenan por nombre.

## Hallazgos

1. **El exacto es la referencia en Small.** Optimiza el costo con recargas, así que ninguna técnica le gana. La búsqueda iterada queda a 1,52 % en promedio y coincide con el óptimo en `small_4` y `small_5`. En `small_3` el exacto llega a 4216,98, y las mejores heurísticas (búsqueda iterada y 2-aproximación + 2-opt) a 4367,91.
2. **Con pocos clientes, el orden que no ve las recargas pierde.** En `adv_unreachable_battery` (3 clientes atendibles) el exacto vuela 81,75 y las técnicas que ordenan con la matriz, 95,89 (17,3 % más). Con menos de 4 clientes el double-bridge no se puede aplicar, así que la búsqueda iterada prueba los a lo sumo 6 órdenes con el costo con recargas y llega al óptimo, igual que en `small_5`.
3. **La búsqueda iterada gana en Medium, Large y Extreme.** Las demás quedan entre 5,8 % y 35,7 % por encima. En Extreme cuesta el doble de tiempo que las constructivas, dentro del límite.
4. **2-opt aporta la mayor parte de la mejora.** El vecino más cercano queda entre 13,2 % y 24,4 % sobre la mejor ruta; con 2-opt baja a entre 8,6 % y 13,2 %.
5. **La 2-aproximación es la peor en la práctica (20,6 % a 35,7 %), pero es la única con garantía.** La garantía (≤ 2 × óptimo) es sobre el costo del orden sin recargas, no sobre la ruta final. Mejorada con 2-opt es segunda en Medium y Large.
6. **El peor caso cabe con margen moderado.** `extreme_max` usa entre 3,98 y 4,15 s de 5, y la preparación sola usa el 44 % del límite. En un equipo unas 2,2 veces más lento que el de la medición, la preparación por sí sola llegaría al límite. La búsqueda iterada completa sus 200 iteraciones, así que el resultado es reproducible; en un equipo más lento el resguardo de tiempo la cortaría antes y el costo podría variar entre corridas.
7. **La cota del árbol de expansión mínima garantiza poco.** El `gap_cota` de la búsqueda iterada va de 32 % a 119 %: el árbol ignora los desvíos para recargar y un árbol cuesta bastante menos que un ciclo. Ninguna ruta puede estar más lejos del óptimo que eso, pero para comparar técnicas se usa `gap_mejor`.
8. **La memoria la domina el grafo de misión.** Va de 0,02 MB en Small a 24,2 MB en `extreme_max`, muy por debajo de los límites. En `extreme_max` los cinco algoritmos usan lo mismo: el pico es el de la preparación (matriz de distancias y predecesores), y lo que agrega cada algoritmo, de orden n, es menor. En los casos más chicos las diferencias entre algoritmos son de kilobytes.
9. **El grafo crece rápido con la entrada (`escenarios.csv`).** De 11 nodos y 36 aristas en `small_5` a 1735 nodos y 198 915 aristas en `extreme_max`; la preparación pasa de 0,04 ms a 2,22 s.
10. **Las estaciones críticas solo aparecen en el caso diseñado para eso.** En `adv_critical_station`, S1 es el único paso de la base a S2 y el análisis de Tarjan la identifica. Ningún escenario generado tiene estaciones críticas: con la batería en 1,2 × la autonomía mínima (de 610 a 1930 en un área de 1000 × 1000), la red de recarga queda tan conectada que perder una estación no aísla a otras. El costo de la red mínima de soporte va de 20 en `adv_unreachable_battery` a 3803,6 en `extreme_5`.
11. **Robustez ante casos adversariales.** Las 36 rutas son válidas y cada caso se comporta como se esperaba:
    - `adv_enclosed`: excluye a C1 por obstáculos;
    - `adv_unreachable_battery`: excluye a C4 por batería, con 1 recarga;
    - `adv_corridor`: cruza el pasillo de ancho 2 en línea recta;
    - `adv_concave_trap`: rodea la U;
    - `adv_collinear`: vuela sobre los bordes, que está permitido;
    - `adv_critical_station`: S1 es crítica, y todas las técnicas dan la misma ruta, de 186,06, con 5 recargas en S1 y S2.
12. **Las recargas crecen con el tamaño.** La búsqueda iterada hace en promedio 1,8 recargas en Small, 4,8 en Medium, 10,0 en Large y 33,3 en Extreme.

## Rutas de ejemplo (`rutas/`)

Cada ruta está en TXT (formato de `docs/decisiones.md` §6) y dibujada en SVG, que se abre con cualquier navegador y se puede insertar en un documento o una presentación.

| Ruta | Qué muestra |
| --- | --- |
| `adv_concave_trap_branch_and_bound` | Rodeo de la trampa cóncava: entra al hueco de la U por la abertura y la rodea por fuera. |
| `adv_enclosed_branch_and_bound` | Cliente encerrado, excluido por obstáculos (cruz roja). |
| `adv_unreachable_battery_branch_and_bound` | Cliente excluido por batería y una recarga en la estación; es la ruta de 81,75 del hallazgo 2. |
| `small_3_branch_and_bound` y `small_3_mst_approximation_2opt` | El óptimo (4216,98) frente a la 2-aproximación + 2-opt (4367,91), una de las dos mejores heurísticas en ese escenario. |
| `adv_critical_station_branch_and_bound` | Estaciones en cadena: para llegar a los clientes cercanos a S2 hay que recargar en S1, la estación crítica. |
| `medium_1_iterated_local_search` | Ruta con varias recargas en estaciones y en la base. |
| `extreme_1_iterated_local_search` | 529 clientes: se ven los desvíos hacia las estaciones en forma de estrella. |
