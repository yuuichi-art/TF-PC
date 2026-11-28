// Las pruebas usan assert; se anula NDEBUG para que sigan activas al compilar en Release.
#undef NDEBUG

#include "../src/solvers/SolverExacto.hpp"
#include "../src/solvers/SolverHeuristico.hpp"
#include "../src/solvers/SolverMision.hpp"
#include "../src/grafo/GrafoMision.hpp"
#include "../src/grafo/ArbolMinimo.hpp"
#include "../src/escenario/GeneradorDatasets.hpp"
#include "../src/escenario/ArchivoEscenario.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace geodrone;
using Matriz = std::vector<std::vector<double>>;

const double TOLERANCIA = 1e-6;

// Costo del ciclo base -> clientes en ese orden -> base, sin recargas.
double costoCicloAMano(const Matriz& distancias, int base, const std::vector<int>& orden) {
    double costo = 0.0;
    int posicion = base;
    for (int cliente : orden) {
        costo += distancias[posicion][cliente];
        posicion = cliente;
    }
    return costo + distancias[posicion][base];
}

// Costo real del orden: distancia volada con las recargas que inserta el planificador.
double costoReal(const PlanificadorRecargas& planificador, const std::vector<int>& orden) {
    PlanRecargas plan = planificador.planificar(orden);
    assert(plan.factible);
    return plan.costo;
}

// Fuerza bruta: prueba todos los órdenes y devuelve el menor costo real. O(n! · n); solo para n pequeño.
double fuerzaBruta(const PlanificadorRecargas& planificador, std::vector<int> clientes) {
    std::sort(clientes.begin(), clientes.end());
    double mejor = INF;
    do {
        mejor = std::min(mejor, costoReal(planificador, clientes));
    } while (std::next_permutation(clientes.begin(), clientes.end()));
    return mejor;
}

// Menor costo del ciclo sin recargas, por fuerza bruta: el óptimo del orden "geométrico".
std::vector<int> mejorOrdenSinRecargas(const Matriz& distancias, int base, std::vector<int> clientes) {
    std::sort(clientes.begin(), clientes.end());
    std::vector<int> mejorOrden = clientes;
    double mejor = INF;
    do {
        double costo = costoCicloAMano(distancias, base, clientes);
        if (costo < mejor) {
            mejor = costo;
            mejorOrden = clientes;
        }
    } while (std::next_permutation(clientes.begin(), clientes.end()));
    return mejorOrden;
}

bool esPermutacionDe(std::vector<int> orden, std::vector<int> clientes) {
    std::sort(orden.begin(), orden.end());
    std::sort(clientes.begin(), clientes.end());
    return orden == clientes;
}

Matriz matrizEuclidiana(const std::vector<Punto>& puntos) {
    Matriz distancias(puntos.size(), std::vector<double>(puntos.size()));
    for (size_t i = 0; i < puntos.size(); ++i) {
        for (size_t j = 0; j < puntos.size(); ++j) distancias[i][j] = puntos[i].distancia(puntos[j]);
    }
    return distancias;
}

std::vector<Punto> puntosAleatorios(int clientes, int maximo, std::mt19937& rng) {
    std::uniform_int_distribution<int> coordenada(0, maximo);
    std::vector<Punto> puntos;
    for (int i = 0; i <= clientes; ++i) puntos.emplace_back(coordenada(rng), coordenada(rng));
    return puntos;
}

// Escenario sin obstáculos, sin estaciones y con batería de sobra: el primer punto es la base y
// el resto son clientes. El costo con recargas es el del ciclo, así que el exacto resuelve el
// problema del viajante clásico. Las claves de los clientes son 1..N, como en la matriz euclidiana.
Escenario escenarioLibre(const std::vector<Punto>& puntos) {
    Escenario s;
    s.nombre = "libre";
    s.bateria = 1e9;
    s.base = puntos[0];
    s.clientes.assign(puntos.begin() + 1, puntos.end());
    return s;
}

// Escenario generado con su batería (autonomía mínima × 1,2): hacen falta recargas.
Escenario generadoConBateria(Categoria categoria, uint64_t semilla) {
    return GeneradorDatasets::generar(categoria, semilla);
}

// El exacto devuelve una permutación de los clientes, su costo es el costo real de ese orden y
// coincide con el de la fuerza bruta.
ResultadoExacto verificarOptimo(const PlanificadorRecargas& planificador, const std::vector<int>& clientes) {
    ResultadoExacto resultado = SolverExacto::resolver(planificador, clientes);
    assert(esPermutacionDe(resultado.orden, clientes));
    assert(std::abs(costoReal(planificador, resultado.orden) - resultado.costo) < TOLERANCIA);
    assert(std::abs(resultado.costo - fuerzaBruta(planificador, clientes)) < TOLERANCIA);
    return resultado;
}

// ---------------------------------------------------------------------------------------------
// Solver exacto
// ---------------------------------------------------------------------------------------------

void probarEjemplosAMano() {
    std::cout << "[PRUEBA] 1. Casos calculados a mano..." << std::endl;

    // Cuadrado de lado 10 con la base en una esquina: el óptimo es el perímetro, 40.
    SolverMision cuadrado(escenarioLibre({Punto(0, 0), Punto(10, 0), Punto(10, 10), Punto(0, 10)}));
    assert(std::abs(verificarOptimo(cuadrado.planificador(), {1, 2, 3}).costo - 40.0) < TOLERANCIA);

    // Puntos en una recta: base en 0 y clientes en 1, -2 y 4. El vecino más cercano haría
    // 0 -> 1 -> -2 -> 4 -> 0 = 14; el óptimo es 12 (por ejemplo 0 -> 1 -> 4 -> -2 -> 0).
    SolverMision linea(escenarioLibre({Punto(0, 0), Punto(1, 0), Punto(-2, 0), Punto(4, 0)}));
    assert(std::abs(costoCicloAMano(linea.mision().distancias(), 0, {1, 2, 3}) - 14.0) < TOLERANCIA);
    assert(std::abs(verificarOptimo(linea.planificador(), {1, 2, 3}).costo - 12.0) < TOLERANCIA);

    std::cout << "  -> OK\n" << std::endl;
}

void probarCasosBorde() {
    std::cout << "[PRUEBA] 2. Casos borde: sin clientes, un cliente y demasiados clientes..." << std::endl;

    SolverMision solver(escenarioLibre({Punto(0, 0), Punto(3, 4)}));
    ResultadoExacto vacio = SolverExacto::resolver(solver.planificador(), {});
    assert(vacio.orden.empty() && vacio.costo == 0.0);

    ResultadoExacto unico = SolverExacto::resolver(solver.planificador(), {1});
    assert(unico.orden == std::vector<int>{1} && std::abs(unico.costo - 10.0) < TOLERANCIA);

    std::vector<int> demasiados(SolverExacto::MAX_CLIENTES + 1, 1);
    bool rechazado = false;
    try {
        SolverExacto::resolver(solver.planificador(), demasiados);
    } catch (const std::invalid_argument&) {
        rechazado = true;
    }
    assert(rechazado);

    std::cout << "  -> OK\n" << std::endl;
}

void probarAleatoriasContraFuerzaBruta() {
    std::cout << "[PRUEBA] 3. Instancias aleatorias sin restricciones, de 1 a 8 clientes, contra fuerza bruta..."
              << std::endl;

    std::mt19937 rng(2026);
    for (int n = 1; n <= 8; ++n) {
        for (int instancia = 0; instancia < 10; ++instancia) {
            SolverMision solver(escenarioLibre(puntosAleatorios(n, 100, rng)));
            verificarOptimo(solver.planificador(), solver.clientesAtendibles());
        }
    }

    std::cout << "  -> OK\n" << std::endl;
}

void probarEscenariosConRecargas(const std::string& carpetaAdversarial) {
    std::cout << "[PRUEBA] 4. Escenarios con obstaculos y recargas contra fuerza bruta;"
              << " el exacto nunca pierde contra el mejor orden sin recargas..." << std::endl;

    std::vector<Escenario> escenarios;
    for (uint64_t semilla = 1; semilla <= 15; ++semilla) {
        escenarios.push_back(generadoConBateria(Categoria::SMALL, semilla));
    }
    for (const char* nombre : {"adv_collinear", "adv_enclosed", "adv_corridor", "adv_concave_trap",
                               "adv_unreachable_battery", "adv_critical_station"}) {
        escenarios.push_back(ArchivoEscenario::cargar(carpetaAdversarial + "/" + nombre + ".txt"));
    }

    int mejorados = 0;
    for (const Escenario& s : escenarios) {
        SolverMision solver(s);
        std::vector<int> clientes = solver.clientesAtendibles();
        if (clientes.size() > 8) clientes.resize(8);   // La fuerza bruta con 9 o más tarda demasiado

        ResultadoExacto exacto = verificarOptimo(solver.planificador(), clientes);

        // El orden óptimo sin recargas (el ciclo más corto sobre la matriz) nunca puede ganarle
        // al exacto, que optimiza el costo con recargas, y en escenarios con recargas suele perder.
        const Matriz& distancias = solver.mision().distancias();
        std::vector<int> ordenGeometrico = mejorOrdenSinRecargas(distancias, solver.mision().claveBase(), clientes);
        double costoGeometrico = costoReal(solver.planificador(), ordenGeometrico);
        assert(exacto.costo <= costoGeometrico + TOLERANCIA);
        if (exacto.costo < costoGeometrico - TOLERANCIA) ++mejorados;
    }
    std::cout << "  El orden optimo sin recargas daba una ruta mas larga en " << mejorados << " de "
              << escenarios.size() << " escenarios" << std::endl;
    assert(mejorados > 0);

    std::cout << "  -> OK\n" << std::endl;
}

void probarPoda() {
    std::cout << "[PRUEBA] 5. La poda evita recorrer todos los ordenes..." << std::endl;

    // Con 10 clientes hay 10! = 3 628 800 órdenes completos; el árbol entero tiene aún más nodos.
    std::mt19937 rng(7);
    for (int instancia = 0; instancia < 5; ++instancia) {
        SolverMision solver(escenarioLibre(puntosAleatorios(10, 1000, rng)));
        ResultadoExacto resultado = SolverExacto::resolver(solver.planificador(), solver.clientesAtendibles());
        std::cout << "  10 clientes sin recargas: " << resultado.nodosExplorados << " nodos visitados, "
                  << resultado.nodosPodados << " podas" << std::endl;
        assert(resultado.nodosExplorados < 3628800 / 10);
    }

    // Con recargas la cota es más floja (no las ve), pero la poda sigue siendo eficaz.
    RangosCategoria diezClientes = GeneradorDatasets::rangosPeorCaso(Categoria::SMALL);
    for (uint64_t semilla = 1; semilla <= 5; ++semilla) {
        Escenario s = GeneradorDatasets::generarGeometria(diezClientes, Categoria::SMALL, semilla);
        s.bateria = GeneradorDatasets::bateriaPara(s);
        SolverMision solver(s);
        ResultadoExacto resultado = SolverExacto::resolver(solver.planificador(), solver.clientesAtendibles());
        std::cout << "  10 clientes con recargas: " << resultado.nodosExplorados << " nodos visitados, "
                  << resultado.nodosPodados << " podas" << std::endl;
        assert(resultado.nodosExplorados < 3628800 / 10);
    }

    std::cout << "  -> OK\n" << std::endl;
}

// ---------------------------------------------------------------------------------------------
// Heurísticas
// ---------------------------------------------------------------------------------------------

struct Instancia {
    Matriz distancias;
    int base;
    std::vector<int> clientes;
};

Instancia instanciaAleatoria(int n, std::mt19937& rng) {
    Instancia instancia{matrizEuclidiana(puntosAleatorios(n, 1000, rng)), 0, {}};
    for (int i = 1; i <= n; ++i) instancia.clientes.push_back(i);
    return instancia;
}

// Instancia con obstáculos a partir de un escenario generado (solo geometría).
Instancia instanciaDeEscenario(Categoria categoria, uint64_t semilla) {
    GrafoMision mision(GeneradorDatasets::generarGeometria(GeneradorDatasets::rangosDe(categoria), categoria, semilla));
    Instancia instancia{mision.distancias(), mision.claveBase(), {}};
    for (int c = 0; c < mision.numClientes(); ++c) instancia.clientes.push_back(mision.claveCliente(c));
    return instancia;
}

// Ningún intercambio 2-opt acorta la ruta: es un óptimo local.
bool esOptimoLocal2Opt(const Matriz& distancias, int base, const std::vector<int>& orden) {
    std::vector<int> ciclo = {base};
    ciclo.insert(ciclo.end(), orden.begin(), orden.end());
    ciclo.push_back(base);
    int n = static_cast<int>(orden.size());
    for (int i = 1; i < n; ++i) {
        for (int j = i + 1; j <= n; ++j) {
            double delta = distancias[ciclo[i - 1]][ciclo[j]] + distancias[ciclo[i]][ciclo[j + 1]]
                         - distancias[ciclo[i - 1]][ciclo[i]] - distancias[ciclo[j]][ciclo[j + 1]];
            if (delta < -1e-6) return false;
        }
    }
    return true;
}

void probarHeuristicasAMano() {
    std::cout << "[PRUEBA] 6. Heuristicas en los casos calculados a mano..." << std::endl;

    // Recta: base en 0, clientes en 1, -2 y 4. El vecino más cercano hace 0 -> 1 -> -2 -> 4 -> 0 = 14
    // y 2-opt lo corrige hasta el óptimo, 12.
    Matriz linea = matrizEuclidiana({Punto(0, 0), Punto(1, 0), Punto(-2, 0), Punto(4, 0)});
    std::vector<int> voraz = SolverHeuristico::vecinoMasCercano(linea, 0, {1, 2, 3});
    assert(voraz == std::vector<int>({1, 2, 3}));
    assert(std::abs(SolverHeuristico::costoCiclo(linea, 0, voraz) - 14.0) < TOLERANCIA);
    assert(SolverHeuristico::aplicar2Opt(linea, 0, voraz));
    assert(std::abs(SolverHeuristico::costoCiclo(linea, 0, voraz) - 12.0) < TOLERANCIA);

    // Sin clientes, todas devuelven una ruta vacía.
    SolverMision solver(escenarioLibre({Punto(0, 0), Punto(1, 0), Punto(-2, 0), Punto(4, 0)}));
    assert(SolverHeuristico::vecinoMasCercano(linea, 0, {}).empty());
    assert(SolverHeuristico::dosAproximacion(linea, 0, {}).empty());
    assert(SolverHeuristico::busquedaLocalIterada(solver.planificador(), {}, 1).orden.empty());

    std::cout << "  -> OK\n" << std::endl;
}

void probarHeuristicasDanOrdenesValidos() {
    std::cout << "[PRUEBA] 7. Cada heuristica devuelve una permutacion; 2-opt nunca empeora..." << std::endl;

    std::mt19937 rng(42);
    std::vector<Instancia> instancias;
    for (int n : {1, 2, 3, 4, 5, 20, 60}) instancias.push_back(instanciaAleatoria(n, rng));
    instancias.push_back(instanciaDeEscenario(Categoria::MEDIUM, 1));
    instancias.push_back(instanciaDeEscenario(Categoria::LARGE, 1));

    for (const Instancia& caso : instancias) {
        std::vector<int> voraz = SolverHeuristico::vecinoMasCercano(caso.distancias, caso.base, caso.clientes);
        std::vector<int> aprox = SolverHeuristico::dosAproximacion(caso.distancias, caso.base, caso.clientes);
        assert(esPermutacionDe(voraz, caso.clientes) && esPermutacionDe(aprox, caso.clientes));

        for (std::vector<int> inicio : {voraz, aprox}) {
            double antes = SolverHeuristico::costoCiclo(caso.distancias, caso.base, inicio);
            assert(SolverHeuristico::aplicar2Opt(caso.distancias, caso.base, inicio));
            assert(esPermutacionDe(inicio, caso.clientes));
            assert(SolverHeuristico::costoCiclo(caso.distancias, caso.base, inicio) <= antes + TOLERANCIA);
            assert(esOptimoLocal2Opt(caso.distancias, caso.base, inicio));
        }
    }

    std::cout << "  -> OK\n" << std::endl;
}

void probarGarantiaAproximacion() {
    std::cout << "[PRUEBA] 8. La 2-aproximacion cumple costo <= 2 x arbol minimo <= 2 x optimo..." << std::endl;

    // Sin restricciones, el exacto da el óptimo del ciclo, que es contra el que vale la garantía.
    std::mt19937 rng(9);
    for (int n = 1; n <= 9; ++n) {
        for (int instancia = 0; instancia < 5; ++instancia) {
            SolverMision solver(escenarioLibre(puntosAleatorios(n, 1000, rng)));
            const Matriz& distancias = solver.mision().distancias();
            std::vector<int> orden = SolverHeuristico::dosAproximacion(distancias, 0, solver.clientesAtendibles());
            double aprox = SolverHeuristico::costoCiclo(distancias, 0, orden);
            double optimo = SolverExacto::resolver(solver.planificador(), solver.clientesAtendibles()).costo;
            assert(aprox <= 2.0 * optimo + TOLERANCIA);
        }
    }

    // En instancias grandes no hay óptimo para comparar, pero sí el árbol mínimo, que es menor.
    for (uint64_t semilla = 1; semilla <= 3; ++semilla) {
        Instancia caso = instanciaDeEscenario(Categoria::LARGE, semilla);
        std::vector<int> nodos = {caso.base};
        nodos.insert(nodos.end(), caso.clientes.begin(), caso.clientes.end());
        double costoArbol = arbolMinimoPrim(caso.distancias, nodos).costo;
        std::vector<int> orden = SolverHeuristico::dosAproximacion(caso.distancias, caso.base, caso.clientes);
        double aprox = SolverHeuristico::costoCiclo(caso.distancias, caso.base, orden);
        assert(costoArbol <= aprox + TOLERANCIA && aprox <= 2.0 * costoArbol + TOLERANCIA);
    }

    std::cout << "  -> OK\n" << std::endl;
}

void probarBusquedaLocalIterada(const std::string& carpetaAdversarial) {
    std::cout << "[PRUEBA] 9. Busqueda local iterada: mejora el costo real, es reproducible y respeta el tiempo..."
              << std::endl;

    // Con recargas: nunca peor que el 2-opt de su ruta inicial, devuelve una permutación y la
    // misma semilla da la misma ruta.
    for (uint64_t semilla = 1; semilla <= 3; ++semilla) {
        SolverMision solver(generadoConBateria(Categoria::MEDIUM, semilla));
        const PlanificadorRecargas& planificador = solver.planificador();
        const Matriz& distancias = solver.mision().distancias();
        const std::vector<int>& clientes = solver.clientesAtendibles();
        std::vector<int> inicio = SolverHeuristico::vecinoMasCercano(distancias, 0, clientes);
        std::vector<int> optimoLocal = inicio;
        SolverHeuristico::aplicar2Opt(distancias, 0, optimoLocal);

        SolverHeuristico::ResultadoBusquedaIterada primera =
            SolverHeuristico::busquedaLocalIterada(planificador, inicio, semilla);
        SolverHeuristico::ResultadoBusquedaIterada segunda =
            SolverHeuristico::busquedaLocalIterada(planificador, inicio, semilla);
        assert(esPermutacionDe(primera.orden, clientes) && !primera.cortadaPorTiempo);
        assert(primera.orden == segunda.orden);
        assert(primera.iteraciones == SolverHeuristico::ITERACIONES_POR_DEFECTO);
        assert(costoReal(planificador, primera.orden) <= costoReal(planificador, optimoLocal) + TOLERANCIA);
    }

    // En Small, ninguna heurística le gana al exacto: todas se evalúan con el mismo planificador.
    int iguales = 0;
    for (uint64_t semilla = 1; semilla <= 10; ++semilla) {
        SolverMision solver(generadoConBateria(Categoria::SMALL, semilla));
        double optimo = solver.resolver(Algoritmo::BRANCH_AND_BOUND).costo;
        for (Algoritmo algoritmo : todosLosAlgoritmos()) {
            assert(optimo <= solver.resolver(algoritmo).costo + TOLERANCIA);
        }
        if (solver.resolver(Algoritmo::BUSQUEDA_LOCAL_ITERADA).costo <= optimo + TOLERANCIA) ++iguales;
    }
    std::cout << "  La busqueda local iterada llego al optimo en " << iguales << " de 10 escenarios Small" << std::endl;

    // Con menos de 4 clientes prueba todos los órdenes, así que da el óptimo del exacto. Regresión:
    // small_5 y adv_unreachable_battery (3 atendibles) quedaban un 13 % y un 17 % sobre el exacto.
    std::vector<Escenario> chicos = {generadoConBateria(Categoria::SMALL, 5),
                                     ArchivoEscenario::cargar(carpetaAdversarial + "/adv_unreachable_battery.txt")};
    for (const Escenario& escenario : chicos) {
        SolverMision solver(escenario);
        assert(solver.clientesAtendibles().size() == 3);
        double optimo = solver.resolver(Algoritmo::BRANCH_AND_BOUND).costo;
        assert(std::abs(solver.resolver(Algoritmo::BUSQUEDA_LOCAL_ITERADA).costo - optimo) < TOLERANCIA);
    }

    // Con un límite de 30 ms y muchas iteraciones pedidas, se detiene a tiempo.
    SolverMision grande(generadoConBateria(Categoria::LARGE, 2));
    const std::vector<int>& clientes = grande.clientesAtendibles();
    std::vector<int> inicio = SolverHeuristico::vecinoMasCercano(grande.mision().distancias(), 0, clientes);
    auto comienzo = SolverHeuristico::Reloj::now();
    SolverHeuristico::ResultadoBusquedaIterada limitada = SolverHeuristico::busquedaLocalIterada(
        grande.planificador(), inicio, 1, 1000000, comienzo + std::chrono::milliseconds(30));
    double transcurridoMs =
        std::chrono::duration<double, std::milli>(SolverHeuristico::Reloj::now() - comienzo).count();
    assert(limitada.cortadaPorTiempo && esPermutacionDe(limitada.orden, clientes));
    assert(transcurridoMs < 30.0 + 200.0);   // Margen para la última pasada de 2-opt y el sistema

    std::cout << "  -> OK\n" << std::endl;
}

int main(int argc, char* argv[]) {
    std::ios_base::sync_with_stdio(false);
    std::cin.tie(NULL);

    // CTest pasa la carpeta de los casos adversariales como argumento.
    std::string carpetaAdversarial = argc > 1 ? argv[1] : "data/adversarial";

    std::cout << "=========================================================" << std::endl;
    std::cout << "   GEODRONE CHALLENGE - PRUEBAS DE LOS SOLVERS           " << std::endl;
    std::cout << "=========================================================\n" << std::endl;

    probarEjemplosAMano();
    probarCasosBorde();
    probarAleatoriasContraFuerzaBruta();
    probarEscenariosConRecargas(carpetaAdversarial);
    probarPoda();
    probarHeuristicasAMano();
    probarHeuristicasDanOrdenesValidos();
    probarGarantiaAproximacion();
    probarBusquedaLocalIterada(carpetaAdversarial);

    std::cout << "=========================================================" << std::endl;
    std::cout << "   TODAS LAS PRUEBAS DE LOS SOLVERS PASARON              " << std::endl;
    std::cout << "=========================================================" << std::endl;
    return 0;
}
