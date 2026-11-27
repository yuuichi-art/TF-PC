#ifndef GEODRONE_SOLVEREXACTO_HPP
#define GEODRONE_SOLVEREXACTO_HPP

#include "PlanificadorRecargas.hpp"

#include <vector>

namespace geodrone {

/**
 * @brief Resultado del solver exacto.
 */
struct ResultadoExacto {
    std::vector<int> orden;         // Claves de los clientes en el orden de visita óptimo
    double costo = 0.0;             // Costo de la ruta con las recargas insertadas
    long long nodosExplorados = 0;  // Nodos del árbol de búsqueda visitados
    long long nodosPodados = 0;     // Ramas descartadas por la cota
};

/**
 * @brief Solver exacto para instancias Small: branch and bound sobre el orden de visita (RF07).
 *
 * Recorre en profundidad el árbol de órdenes posibles: cada nivel elige el siguiente cliente.
 * Cada rama lleva el estado del dron (posición, batería y costo volado) y lo extiende con el
 * planificador de recargas, así que el costo de una ruta parcial ya incluye sus recargas.
 * En cada nodo descarta la rama si costo real acumulado + cota ≥ mejor ruta conocida.
 *
 * Cota inferior: árbol de expansión mínima (Prim) de {posición actual, clientes pendientes,
 * base}. Lo que falta volar pasa por todos esos nodos, y desviarse a recargar solo agrega
 * distancia: nunca cuesta menos que un camino que los une, y todo camino es un árbol, así que
 * tampoco menos que el árbol mínimo. Por eso la poda nunca descarta una ruta mejor.
 *
 * Para encontrar pronto una buena ruta, y así podar más, los hijos se exploran del cliente
 * más cercano al más lejano.
 *
 * Garantía: el orden devuelto da la ruta más corta entre todos los órdenes posibles, con las
 * recargas insertadas por la regla común del planificador (docs/decisiones.md §4). No es el
 * óptimo de cualquier forma de recargar: la regla misma es greedy.
 *
 * Complejidad: O(n! · (n^2 + R^2)) en el peor caso (n! órdenes; en cada nodo, Prim O(n^2) y un
 * tramo del planificador, O(R^2) si hay que recargar). La poda reduce muchísimo los nodos
 * visitados en la práctica (ver nodosExplorados). Espacio O(n) de recursión.
 * Límite práctico: MAX_CLIENTES.
 */
class SolverExacto {
public:
    // El máximo de Small. Con 12 clientes el peor caso medido supera 1 s (docs/decisiones.md §3).
    static constexpr int MAX_CLIENTES = 10;

    /**
     * @param planificador Planificador de recargas del escenario; también da la matriz de
     *                     distancias y la base.
     * @param clientes     Claves de los clientes a visitar. Deben ser atendibles: conectados a la
     *                     base y con 2·dRecarga ≤ B (los que deja SolverMision).
     * Lanza std::invalid_argument si hay más de MAX_CLIENTES clientes.
     */
    static ResultadoExacto resolver(const PlanificadorRecargas& planificador, const std::vector<int>& clientes);
};

} // namespace geodrone

#endif // GEODRONE_SOLVEREXACTO_HPP
