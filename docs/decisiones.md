# Decisiones de diseño — GeoDrone Challenge

Decisiones de diseño del sistema y su justificación: el modelo de misión, la geometría, los algoritmos, el juez, los formatos de archivo, los límites de cada categoría y lo que queda fuera del alcance.

## 1. Modelo de misión

- Un solo dron por misión.
- La ruta es un ciclo: base → clientes → base.
- Todos los clientes son obligatorios y se visitan una vez.
- El costo es la distancia total volada, incluidos los desvíos a recargar.
- La batería se mide en unidades de distancia y empieza llena.
- La recarga es instantánea y completa, en las estaciones y en la base.
- Un cliente inalcanzable se excluye de la misión y se reporta; la ruta sigue con los demás.

## 2. Geometría

- Coordenadas en `double` con tolerancia `EPS = 1e-9`.
- Los datasets usan coordenadas enteras en un rango acotado.
- Los obstáculos son polígonos simples, convexos o cóncavos.
- Volar tocando un borde o un vértice está permitido; atravesar el interior, no.
- `AREA` es el límite operativo: al cargar un escenario, todo punto (base, estaciones, clientes y vértices de obstáculos) debe estar en `[0, ancho] × [0, alto]`. Como el rectángulo es convexo y las trayectorias solo unen esos puntos con tramos rectos, ninguna ruta sale del área sin necesidad de comprobarlo tramo a tramo.
- La base dentro de un obstáculo es un error del archivo. Una estación o un cliente dentro de un obstáculo se acepta: queda aislado (el cliente se excluye por `OBSTACLES`).
- El generador aleatorio crea solo polígonos convexos sin solape, usando envolvente convexa.
- Los obstáculos cóncavos aparecen solo en casos adversariales hechos a mano.

## 3. Algoritmos

| Componente | Técnica |
| --- | --- |
| Escenarios | Lectura y escritura del TXT (§6), con validación del área y de la base (§2) |
| Obstáculos | Polígonos simples, convexos o cóncavos; un muro es un polígono delgado |
| Geometría y validación de tramos | Producto cruz, intersección de segmentos, punto en polígono |
| Grafo de navegación | Grafo de visibilidad por pares, con filtro por caja envolvente |
| Caminos mínimos | Dijkstra desde cada nodo clave, sin expandir otros nodos clave |
| Solver exacto (Small) | Branch and bound sobre el costo con recargas, con cota de árbol de expansión mínima |
| Heurísticas | Vecino más cercano, 2-aproximación por árbol de expansión mínima, 2-opt, búsqueda local iterada |
| Autonomía y recargas | Los solvers deciden el orden; un paso común inserta las recargas y da el costo real (§4) |
| Autonomía mínima | Búsqueda binaria sobre la autonomía con la que la red de recarga permite atender a todos los clientes (§4) |
| Análisis estructural | DFS: componentes conexas (clientes inalcanzables) y puntos de articulación (Tarjan) en la red de recarga |
| Red mínima de soporte | Prim entre la base y las estaciones; `escenarios.csv` compara su costo entre escenarios |
| Datasets | Generador con semilla y casos adversariales hechos a mano (§7) |
| Juez y benchmark | Verificación de rutas, veredictos con tiempo y memoria dinámica, gap y ranking (§5) |
| Exportación | Rutas en TXT y SVG; resultados, ranking y escenarios en CSV (§6) |

La red de recarga tiene como nodos la base y las estaciones. Dos nodos se conectan si su distancia de vuelo no supera la autonomía.

### Descomposición del problema

El problema completo (visitar todos los clientes con obstáculos y batería limitada) se resuelve en tres subproblemas, cada uno con su algoritmo y su propia garantía:

1. **Geometría → grafo de misión.** El grafo de visibilidad y un Dijkstra desde cada nodo clave dan la matriz de distancias de vuelo entre base, estaciones y clientes. Desde ahí, los obstáculos ya no aparecen: los solvers trabajan sobre una matriz que cumple la desigualdad triangular.
2. **Orden de visita.** Exacto o heurísticas sobre esa matriz.
3. **Recargas.** El planificador inserta las paradas tramo a tramo sobre la red de recarga (§4).

La descomposición es la que hace tratable el problema: el exacto y las heurísticas nunca prueban tramos contra polígonos, y el planificador nunca decide el orden. Su costo es que optimizar el orden por separado no asegura la mejor ruta con recargas; por eso el exacto y la búsqueda local iterada evalúan cada orden con el planificador (ver abajo). No se implementó una descomposición geográfica (agrupar clientes por estación y resolver cada grupo): la búsqueda local iterada ya cabe en los límites de todas las categorías, y esa técnica no tiene una garantía que la justifique.

### Estructura espacial

El filtro por caja envolvente es la consulta espacial del grafo de visibilidad: antes de revisar las aristas de un obstáculo, se descarta con 4 comparaciones si su caja no toca la del tramo. El generador usa además una cuadrícula para repartir los obstáculos sin solape (§2). No se implementó un índice por celdas para el grafo. Medición en `extreme_max`: el grafo de visibilidad tarda 1,42 s y Dijkstra 0,80 s, de unos 2,2 s de preparación (el 44 % del límite). Por cada par de puntos se hacen en promedio solo 6,4 pruebas geométricas reales; recorrer las 150 cajas cuesta como máximo 0,73 s. Un índice ahorraría parte de esos 0,73 s, una estimación no medida, a cambio de casos de borde (tramos sobre los límites de las celdas) que podrían crear aristas inválidas. Si en otro equipo la preparación de `extreme_max` pasara de unos 3,5 s, sería la primera optimización a considerar.

### Qué costo optimiza cada técnica

El costo de una ruta es la distancia volada con las recargas que inserta el planificador (§4). Las técnicas lo usan de dos formas:

- **Constructivas y 2-opt** (vecino más cercano, 2-aproximación y sus versiones con 2-opt): deciden el orden con la matriz de distancias, sin ver las recargas. 2-opt necesita evaluar cada intercambio en O(1), y el costo con recargas cuesta O(n · R²) por ruta.
- **Exacto y búsqueda local iterada**: optimizan el costo con recargas. El exacto lleva en cada rama el estado del dron (posición, batería y costo volado) y lo extiende tramo a tramo con el planificador. La búsqueda iterada mejora cada candidata con 2-opt sobre la matriz, pero la acepta solo si su ruta con recargas es más corta. Con menos de 4 clientes no hay double-bridge posible, así que prueba los a lo sumo 3! = 6 órdenes con el costo con recargas: en esos casos da el mismo resultado que el exacto.

Por qué el exacto y la búsqueda iterada usan el costo con recargas: el orden más corto sin recargas no siempre da la ruta más corta con recargas. En 50 escenarios Small con 10 clientes, el orden óptimo sin recargas dio una ruta real más larga que el óptimo con recargas en 45, un 9,7 % en promedio y hasta un 27,8 %. Comparado con optimizar solo el orden, el costo con recargas acorta las rutas del exacto en Small hasta un 11,5 % y las de la búsqueda iterada en Medium, Large y Extreme entre 0,6 % y 11,2 %, con a lo sumo un 7 % más de tiempo en Extreme.

Garantía del exacto: el orden que devuelve da la ruta más corta entre todos los órdenes posibles, con las recargas que inserta la regla común. No es el óptimo de cualquier forma de recargar, porque la regla misma es greedy. Como todas las técnicas usan esa regla, en Small ninguna heurística le gana y su ruta sirve de referencia para el gap.

La cota del exacto es el árbol de expansión mínima de {posición actual, clientes pendientes, base}. Lo que falta volar pasa por todos esos nodos y desviarse a recargar solo agrega distancia, así que nunca cuesta menos que ese árbol: la poda no descarta una ruta mejor.

El solver exacto admite hasta 10 clientes, el máximo de Small. Medición (Release `-O3`, 50 escenarios Small generados con todos los rangos en su máximo y la batería del generador; el árbol completo con 10 clientes tiene más de 3,6 millones de hojas):

| Clientes | Peor tiempo | Peores nodos visitados |
| --- | --- | --- |
| 10 | 64 ms | 131 512 |
| 12 | 1,43 s | 2 622 913 |

Con 12 clientes el peor caso supera el límite de 1 s de Small; por eso el máximo es 10.

La búsqueda local iterada usa 200 iteraciones fijas, para que cada semilla dé siempre la misma ruta, y un límite de tiempo como resguardo. En el equipo de medición el resguardo no actúa en ningún caso, ni siquiera en `extreme_max` (termina entre 3,98 y 4,15 s según la corrida, antes del corte de 4,5 s); en un equipo más lento podría cortarla antes y entonces el costo variaría entre corridas. Más iteraciones mejoran poco y no caben en el peor caso Extreme (costo con recargas, gap contra la cota, promedio de 3 semillas):

| Iteraciones | 0 (solo 2-opt) | 50 | 200 | 500 | 1000 |
| --- | --- | --- | --- | --- | --- |
| Large | 66,7 % | 51,7 % | 46,8 % | 43,9 % | 43,3 % |
| Extreme | 71,1 % | 59,5 % | 55,9 % | 52,4 % | 50,9 % |
| Extreme: peor tiempo | 4 ms | 0,15 s | 0,58 s | 1,37 s | 2,78 s |

La cota no ve las recargas, por eso estos gaps son altos; sirven para comparar números de iteraciones entre sí. La comparación entre técnicas está en el benchmark (`docs/resultados/`).

## 4. Recargas y búsqueda binaria

`dRecarga(c)` es la distancia de `c` al punto de recarga más cercano entre los alcanzables desde la base (la base o una estación).

Inserción de recargas, recorriendo el orden que entrega el solver:

1. Si con la batería actual se llega al siguiente destino y al llegar queda al menos `dRecarga(destino)`, se vuela directo.
2. Si no, se busca el desvío más corto por la red de recarga: un Dijkstra sobre los puntos de recarga, que parte de los alcanzables con la batería actual y termina en uno desde el cual el destino es seguro con la batería llena. Desviarse a una sola estación es el caso de un salto; si hace falta, el camino encadena varias.
3. Si no existe ese camino, la ruta se marca como infactible.

Búsqueda binaria de la autonomía mínima `B`:

- `B` es factible si, en la red de recarga con aristas de longitud ≤ `B`, cada cliente `c` tiene un punto de recarga alcanzable `s` con `d(s, c) + dRecarga(c) ≤ B`.
- Como el mejor `s` es la recarga más cercana, la condición se reduce a `2 · dRecarga(c) ≤ B`: llegar desde una recarga y volver a una recarga.
- La condición es monótona y coincide con la condición bajo la cual la inserción de recargas siempre encuentra ruta.
- Se busca sobre reales, entre 0 y el doble de la mayor distancia finita de la matriz, con 60 iteraciones fijas. Hace falta el doble porque un cliente lejano puede exigir ir y volver.
- La red compara de forma exacta. La tolerancia de 1e-6 solo se usa al simular la batería tramo a tramo, en el planificador y en el juez; así la autonomía mínima siempre deja ese margen a la simulación.

En el análisis de la consola, un DFS desde la base omite cada estación crítica por turno y muestra qué estaciones antes alcanzables se aíslan. El recorrido cuesta O(R²) en tiempo y O(R) en espacio por estación crítica, con R puntos de recarga incluida la base. La red mínima de soporte que se imprime después usa las distancias de vuelo entre los puntos conectados por geometría y se calcula sin el límite de batería.

Los escenarios generados usan como batería la autonomía mínima × 1,2, redondeada hacia arriba: todos los clientes se pueden atender y aun así hacen falta recargas.

## 5. Programa y juez

Programa:

- Un solo programa de consola, con un módulo para resolver escenarios y otro para el juez.
- Menú interactivo: 1 generar escenarios, 2 resolver un escenario, 3 ejecutar el juez y benchmark, 4 analizar la red de recarga.
- Se ejecuta desde la raíz del proyecto: las rutas por defecto (`data/generated/`, `data/adversarial/`, `output/`) son relativas a ella.
- Con MinGW se enlaza estático, para que el `.exe` funcione en cualquier PC con Windows sin instalar MinGW.
- El menú valida la entrada numérica, vacía la salida en cada mensaje (necesario con `cin.tie(NULL)`), lee rutas con `getline` y ofrece valores por defecto con Enter.
- Código en español, sin tildes ni ñ: `PascalCase` para tipos, `camelCase` para funciones y variables, y `MAYUSCULAS` para constantes. Los comentarios también van en español.
  - **Términos en inglés:** se mantienen los términos técnicos habituales en inglés (*solver*, *dataset*, *benchmark*, *ranking*, *gap*, *branch and bound*, *2-opt*) y los nombres propios (Dijkstra, Prim, Tarjan).
  - **Formatos:** los de §6 no se traducen, porque son datos y no código.

Resolución:

- Resolver un escenario prepara una sola vez el grafo de misión y la red de recarga, y luego aplica el algoritmo elegido. El tiempo y la memoria de una ruta cuentan la preparación más la resolución, como si se resolviera sola, aunque el juez prepare el caso una vez para todos los algoritmos.
- Algoritmos, con el nombre que aparece en los archivos: `branch_and_bound` (solo hasta 10 clientes atendibles), `nearest_neighbor`, `mst_approximation`, `nearest_neighbor_2opt`, `mst_approximation_2opt` e `iterated_local_search` (parte del vecino más cercano y usa la semilla del escenario).
- La búsqueda local iterada se detiene antes de llegar al 90 % del tiempo límite de la categoría, descontando la preparación.

Juez:

- Toma los `.txt` de una carpeta (por defecto `data/generated/`) y, si se pide, los de `data/adversarial/`, y los ejecuta todos de una vez, de menor a mayor tamaño.
- El exacto corre en Small y en los adversariales; las demás técnicas, en todos los casos.
- Verifica cada ruta con código distinto del de los solvers, a partir de la ruta exportada, el escenario y el módulo de geometría:
  - empieza y termina en la base, y cada punto etiquetado está en las coordenadas del escenario;
  - ningún punto sale del área y ningún tramo cruza un obstáculo;
  - la batería, simulada tramo a tramo, nunca baja de 0;
  - cada cliente se visita una vez o está excluido, y cada exclusión es real según el grafo de misión (DFS para `OBSTACLES`, 2·dRecarga > B para `BATTERY`);
  - el costo, las recargas y el orden informados coinciden con la trayectoria.

  La geometría es la misma que usa el grafo de visibilidad, así que la verificación es independiente de los solvers pero no de ese módulo, que tiene sus propias pruebas.
- Veredictos: OK (ruta válida dentro de los límites), WA (ruta inválida), TLE (excede el tiempo), MLE (excede la memoria). Precedencia: WA si la ruta no es válida; si es válida, TLE si excede el tiempo, MLE si excede la memoria y OK en otro caso.
- El tiempo es de reloj (`std::chrono::steady_clock`), no de CPU.
- La memoria es la memoria dinámica (heap): `src/juez/UsoMemoria.cpp` reemplaza `operator new` y `operator delete` por versiones que cuentan los bytes. La de una ruta es el pico por encima de lo que ya estaba reservado al empezar su caso, tomando el mayor entre la preparación y su resolución. Así se mide por algoritmo, no depende de lo que se ejecutó antes y es igual en Windows, Linux y macOS. No incluye la pila ni el código del ejecutable. No se usa el pico de memoria del proceso porque nunca baja: daría la misma cifra a todos los algoritmos de un caso y a todos los casos después del más grande.
- `gap_mejor` es el porcentaje sobre la ruta OK más corta del caso. En Small y en los adversariales esa ruta es la del exacto, que ninguna heurística puede mejorar (§3): ahí `gap_mejor` es la distancia al óptimo conocido. En Medium, Large y Extreme no hay óptimo conocido y la referencia es la mejor técnica de la corrida, así que `gap_mejor` compara técnicas entre sí pero no mide la distancia al óptimo. No se guardan soluciones de referencia aparte: la del exacto ya cubre Small.
- `gap_cota` es el porcentaje sobre el árbol de expansión mínima de la base y los clientes atendibles, que nunca supera al óptimo; es un máximo garantizado de cuánto se aleja la ruta del óptimo.
- Ranking por categoría: más casos OK, luego menor gap medio y, con empate, el nombre del algoritmo. El tiempo medio se informa pero no ordena: los empates de gap aparecen cuando dos técnicas dan las mismas rutas, y entonces sus tiempos difieren en microsegundos que cambian entre corridas. Un margen de tolerancia en el tiempo tampoco sirve, porque no es transitivo y el ordenamiento lo exige.
- La consola muestra «Casos aprobados» como aprobados de los ejecutados por ese algoritmo dentro de la categoría. La «Brecha media» es el promedio del gap frente a la mejor ruta OK de cada escenario. Si el algoritmo no tiene casos OK, la consola presenta ambos promedios con un guion.
- Salidas: `output/judge/results.csv`, `output/judge/ranking.csv`, `output/judge/escenarios.csv` y una ruta por caso y algoritmo en `output/judge/routes/` (formatos en §6).
- `escenarios.csv` describe cada escenario, sin depender del algoritmo: tamaño del grafo de navegación, tiempo de preparación, autonomía mínima, red mínima de soporte, estaciones críticas y excluidos por motivo. Sirve para comparar escenarios entre sí, por ejemplo el costo de la red mínima de soporte o cómo crece el grafo con la entrada. Se calcula después de las rutas del caso, así que no suma a su tiempo ni a su memoria.

## 6. Formatos de archivo

Escenario (TXT, etiquetas en orden fijo; cada obstáculo es su número de vértices seguido de sus coordenadas):

```text
NAME small_001
CATEGORY SMALL
SEED 42
AREA 1000 1000
BATTERY 450
DEPOT 500 500
STATIONS 2
200 300
800 700
CLIENTS 3
120 880
640 150
900 420
OBSTACLES 2
4  300 400  400 400  400 500  300 500
3  600 600  700 600  650 690
```

Ruta exportada (TXT, en `output/<escenario>_<algoritmo>.txt`): resumen, clientes excluidos, orden de nodos clave y trayectoria completa.

- `STATUS` es `OK` o `INFEASIBLE`, y `COST` lleva 6 decimales.
- `EXCLUDED` da la cantidad y luego una línea por cliente con su motivo: `OBSTACLES` (los obstáculos lo separan de la base) o `BATTERY` (2·dRecarga > B).
- En `PATH`, cada punto lleva su etiqueta: `D0` base, `C3` cliente, `S1` estación, `V` vértice de obstáculo.
- Una ruta sin clientes es solo `D0`: el dron no despega.

```text
SCENARIO adv_enclosed
ALGORITHM branch_and_bound
STATUS OK
COST 293.416641
RECHARGES 0
EXCLUDED 1
C1 OBSTACLES
ORDER 4
D0 C3 C2 D0
PATH 5
10 10 D0
90 10 C3
90 90 C2
75 25 V
10 10 D0
```

Resultados del juez (CSV), una fila por escenario y algoritmo:

`escenario,categoria,clientes,algoritmo,veredicto,costo,recargas,excluidos,tiempo_ms,memoria_mb,gap_mejor,gap_cota`

Ranking del juez (CSV): `categoria,posicion,algoritmo,casos_ok,casos,gap_medio,tiempo_medio_ms`.

Escenarios del juez (CSV), una fila por escenario:

`escenario,categoria,clientes,estaciones,obstaculos,vertices_obstaculos,nodos_grafo,aristas_grafo,preparacion_ms,bateria,autonomia_minima,costo_red_soporte,tramo_max_red,estaciones_criticas,excluidos_obstaculos,excluidos_bateria`

Dibujo de la ruta (SVG, junto al TXT al resolver un escenario desde el menú). Muestra obstáculos en gris, la trayectoria en azul, la base como cuadrado rojo, las estaciones como triángulos verdes, los clientes como puntos y los excluidos como cruces rojas, con título y leyenda. Con más de 40 clientes se omiten las etiquetas para que se lea. Es solo visualización: la validación oficial es la del juez.

## 7. Datasets y límites

| Categoría | Clientes | Estaciones | Obstáculos | Vértices de obstáculos | Tiempo | Memoria |
| --- | --- | --- | --- | --- | --- | --- |
| Small | 1–10 | 1–3 | 1–5 | ≤ 30 | 1 s | 256 MB |
| Medium | 11–40 | 3–6 | 5–15 | ≤ 100 | 2 s | 256 MB |
| Large | 41–200 | 6–12 | 15–50 | ≤ 400 | 3 s | 512 MB |
| Extreme | 201–1000 | 12–25 | 50–150 | ≤ 1500 | 5 s | 512 MB |

Los rangos se eligieron con este criterio: construir el grafo de misión (grafo de visibilidad y matriz de distancias) usa como máximo la mitad del tiempo límite, incluso en el peor caso.

Medición de la preparación (grafo de misión y red de recarga; Release `-O3`, equipo de `docs/resultados/`). El peor caso usa todos los rangos en su máximo:

| Caso | Nodos | Aristas | Preparación |
| --- | --- | --- | --- |
| Large, peor caso | 445 | 21 554 | 0,07 s (2 % del límite) |
| Extreme, semillas 1–5 | 783–1 005 | 63 576–108 135 | 0,31–0,54 s |
| Extreme, peor caso (`extreme_max`) | 1 735 | 198 915 | 2,1–2,2 s (43–44 % del límite) |

Dos optimizaciones hacen que el peor caso Extreme quepa, sin cambiar los resultados:

- La validación de tramos no crea vectores en cada llamada: se llama millones de veces al construir el grafo.
- Dijkstra no expande la base, las estaciones ni los clientes, porque un camino mínimo entre obstáculos solo dobla en vértices de obstáculos. Da las mismas distancias (lo comprueba `tests/prueba_grafo.cpp`) en la mitad de tiempo: 0,78 s en vez de 1,59 s en `extreme_max`.

Los casos hechos a mano de `data/adversarial/` usan la categoría `ADVERSARIAL`, con los mismos límites que Small, y semilla 0.

El set de benchmark incluye además `extreme_max`: un Extreme con todos los rangos en su máximo (1000 clientes, 25 estaciones, 150 obstáculos), para comprobar que el peor caso permitido cabe en el límite. En el benchmark tardó entre 3,98 y 4,15 s de 5, según la corrida, con 24 MB de memoria dinámica. Los resultados completos están en [`docs/resultados/`](resultados/README.md).

## 8. Fuera de alcance

- Varios drones.
- Demanda por cliente y capacidad de carga.
- Tasa de consumo distinta de la distancia.
- Prioridades, ventanas de tiempo y clientes opcionales: cambian la función de costo y las reglas de factibilidad de todos los solvers y del juez. Con ventanas de tiempo, incluso decidir si existe una ruta válida es NP-difícil, así que el exacto y la búsqueda binaria perderían las garantías que tienen. El proyecto se concentra en las restricciones geométricas y de autonomía.
- Obstáculos como segmentos sueltos: un muro se modela como un polígono delgado (`adv_enclosed`).
- Held-Karp u otro exacto adicional: el branch and bound resuelve Small dentro del límite.
- Un segundo ejecutable para el juez. Separar los procesos serviría para verificar las rutas con código aparte de los solvers y para medir la memoria de cada ejecución; el juez ya hace ambas cosas dentro del mismo programa (§5).
