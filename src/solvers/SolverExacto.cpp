#include "SolverExacto.hpp"
#include "../grafo/ArbolMinimo.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace geodrone {

namespace {

// Estado de la búsqueda: lo que comparten todas las llamadas recursivas.
struct Busqueda {
    const PlanificadorRecargas& planificador;
    const std::vector<std::vector<double>>& distancias;
    int base;
    const std::vector<int>& clientes;

    std::vector<char> visitado;    // visitado[i]: clientes[i] ya está en la ruta parcial
    std::vector<int> actual;       // Ruta parcial (claves de clientes)
    ResultadoExacto mejor;

    Busqueda(const PlanificadorRecargas& p, const std::vector<int>& c)
        : planificador(p), distancias(p.mision().distancias()), base(p.mision().claveBase()),
          clientes(c), visitado(c.size(), 0) {
        mejor.costo = INF;
    }

    // Árbol de expansión mínima de {posición, clientes pendientes, base}.
    double cotaInferior(int posicion) const {
        std::vector<int> nodos = {posicion};
        for (size_t i = 0; i < clientes.size(); ++i) {
            if (!visitado[i]) nodos.push_back(clientes[i]);
        }
        if (posicion != base) nodos.push_back(base);
        return arbolMinimoPrim(distancias, nodos).costo;
    }

    // Clientes pendientes, del más cercano al más lejano desde `posicion`.
    std::vector<int> candidatosDesde(int posicion) const {
        std::vector<int> candidatos;
        for (size_t i = 0; i < clientes.size(); ++i) {
            if (!visitado[i]) candidatos.push_back(static_cast<int>(i));
        }
        std::sort(candidatos.begin(), candidatos.end(), [&](int a, int b) {
            return distancias[posicion][clientes[a]] < distancias[posicion][clientes[b]];
        });
        return candidatos;
    }

    // estado: el dron después de visitar los clientes de `actual`, con sus recargas.
    void ramificar(const EstadoVuelo& estado) {
        ++mejor.nodosExplorados;

        // Hoja: todos los clientes visitados, solo falta volver a la base (quizás recargando).
        if (actual.size() == clientes.size()) {
            EstadoVuelo final = estado;
            if (planificador.avanzar(final, base) && final.costo < mejor.costo) {
                mejor.costo = final.costo;
                mejor.orden = actual;
            }
            return;
        }

        // Poda: ni en el mejor caso esta rama mejora la ruta conocida.
        if (estado.costo + cotaInferior(estado.posicion) >= mejor.costo) {
            ++mejor.nodosPodados;
            return;
        }

        for (int i : candidatosDesde(estado.posicion)) {
            EstadoVuelo siguiente = estado;
            // Con clientes atendibles siempre se llega; si no, la rama no tiene ruta.
            if (!planificador.avanzar(siguiente, clientes[i])) continue;
            if (siguiente.costo >= mejor.costo) {    // Solo llegar a ese cliente ya iguala la mejor ruta
                ++mejor.nodosPodados;
                continue;
            }
            visitado[i] = 1;
            actual.push_back(clientes[i]);
            ramificar(siguiente);
            // Deshacer la visita deja la ruta parcial y sus marcas listas para probar otro cliente.
            actual.pop_back();
            visitado[i] = 0;
        }
    }
};

} // namespace

ResultadoExacto SolverExacto::resolver(const PlanificadorRecargas& planificador, const std::vector<int>& clientes) {
    if (static_cast<int>(clientes.size()) > MAX_CLIENTES) {
        throw std::invalid_argument("el solver exacto admite hasta " + std::to_string(MAX_CLIENTES) +
                                    " clientes y se pidieron " + std::to_string(clientes.size()));
    }
    // Sin clientes el dron no despega: costo 0.
    if (clientes.empty()) return ResultadoExacto{};

    Busqueda busqueda(planificador, clientes);
    busqueda.ramificar(planificador.estadoInicial());
    return busqueda.mejor;
}

} // namespace geodrone
