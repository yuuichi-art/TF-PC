#include "PlanificadorRecargas.hpp"

#include <algorithm>

namespace geodrone {

namespace {
const double TOL = RedRecarga::TOLERANCIA_BATERIA;
}

PlanificadorRecargas::PlanificadorRecargas(const GrafoMision& mision, const RedRecarga& red)
    : mision_(mision), red_(red) {}

std::vector<double> PlanificadorRecargas::distanciasEnRed(int inicio, double bateria,
                                                          std::vector<int>& anterior) const {
    const std::vector<int>& puntos = red_.puntosAlcanzables();
    int r = static_cast<int>(puntos.size());
    std::vector<double> mejor(r, INF);
    std::vector<char> listo(r, 0);
    anterior.assign(r, -1);

    // Orígenes: los puntos alcanzables con la batería actual, con su distancia como costo inicial.
    for (int i = 0; i < r; ++i) {
        double d = mision_.distancia(inicio, puntos[i]);
        if (d <= bateria + TOL) mejor[i] = d;
    }
    // Dijkstra sin cola de prioridad: con pocos nodos (R ≤ 26) basta buscar el mínimo en cada paso.
    for (int paso = 0; paso < r; ++paso) {
        int u = -1;
        for (int i = 0; i < r; ++i) {
            if (!listo[i] && mejor[i] < INF && (u == -1 || mejor[i] < mejor[u])) u = i;
        }
        if (u == -1) break;
        listo[u] = 1;
        for (int v = 0; v < r; ++v) {
            if (listo[v] || !red_.enlazados(puntos[u], puntos[v])) continue;
            double candidato = mejor[u] + mision_.distancia(puntos[u], puntos[v]);
            if (candidato < mejor[v]) {
                mejor[v] = candidato;
                anterior[v] = u;
            }
        }
    }
    return mejor;
}

int PlanificadorRecargas::elegirUltimaRecarga(const std::vector<double>& mejor, int destino) const {
    const std::vector<int>& puntos = red_.puntosAlcanzables();
    int elegido = -1;
    double mejorTotal = INF;
    for (int i = 0; i < static_cast<int>(puntos.size()); ++i) {
        if (mejor[i] == INF) continue;
        double tramo = mision_.distancia(puntos[i], destino);
        bool seguro = red_.bateria() - tramo + TOL >= red_.distanciaARecarga(destino);
        if (seguro && mejor[i] + tramo < mejorTotal) {
            mejorTotal = mejor[i] + tramo;
            elegido = i;
        }
    }
    return elegido;
}

bool PlanificadorRecargas::buscarCaminoRecarga(int inicio, double bateria, int destino,
                                               std::vector<int>& camino) const {
    std::vector<int> anterior;
    std::vector<double> mejor = distanciasEnRed(inicio, bateria, anterior);
    int ultimo = elegirUltimaRecarga(mejor, destino);
    if (ultimo == -1) return false;

    // Paso 3: reconstruir el camino de recargas siguiendo los predecesores.
    const std::vector<int>& puntos = red_.puntosAlcanzables();
    camino.clear();
    for (int i = ultimo; i != -1; i = anterior[i]) camino.push_back(puntos[i]);
    std::reverse(camino.begin(), camino.end());
    // `inicio` o `destino` pueden ser puntos de recarga: no se repiten como paradas.
    if (!camino.empty() && camino.front() == inicio) camino.erase(camino.begin());
    if (!camino.empty() && camino.back() == destino) camino.pop_back();
    return true;
}

EstadoVuelo PlanificadorRecargas::estadoInicial() const {
    EstadoVuelo estado;
    estado.posicion = mision_.claveBase();
    estado.bateria = red_.bateria();
    return estado;
}

void PlanificadorRecargas::volar(EstadoVuelo& estado, int clave) const {
    double d = mision_.distancia(estado.posicion, clave);
    estado.costo += d;
    estado.bateria -= d;
    estado.posicion = clave;
}

bool PlanificadorRecargas::avanzar(EstadoVuelo& estado, int destino, std::vector<int>* paradas) const {
    // Directo es seguro si, al llegar, queda batería para alcanzar la recarga más cercana del
    // destino: así nunca se llega a un punto del que no se pueda salir.
    bool directoSeguro =
        estado.bateria - mision_.distancia(estado.posicion, destino) + TOL >= red_.distanciaARecarga(destino);
    if (!directoSeguro) {
        std::vector<int> recargas;
        if (!buscarCaminoRecarga(estado.posicion, estado.bateria, destino, recargas)) {
            return false;   // Todavía no se voló nada: el estado queda igual
        }
        for (int parada : recargas) {
            volar(estado, parada);
            estado.bateria = red_.bateria();
            ++estado.recargas;
            if (paradas != nullptr) paradas->push_back(parada);
        }
    }
    volar(estado, destino);
    return true;
}

PlanRecargas PlanificadorRecargas::planificar(const std::vector<int>& ordenClientes) const {
    PlanRecargas resultado;
    EstadoVuelo estado = estadoInicial();
    resultado.secuenciaClaves.push_back(estado.posicion);

    // Sin clientes el dron no despega: la ruta es solo la base.
    if (ordenClientes.empty()) {
        resultado.factible = true;
        return resultado;
    }

    std::vector<int> destinos = ordenClientes;
    destinos.push_back(mision_.claveBase());   // Al final se vuelve a la base

    resultado.factible = true;
    for (int destino : destinos) {
        std::vector<int> paradas;
        if (!avanzar(estado, destino, &paradas)) {
            resultado.factible = false;   // La secuencia queda hasta donde se llegó
            break;
        }
        resultado.secuenciaClaves.insert(resultado.secuenciaClaves.end(), paradas.begin(), paradas.end());
        resultado.secuenciaClaves.push_back(destino);
    }
    resultado.costo = estado.costo;
    resultado.recargas = estado.recargas;
    return resultado;
}

} // namespace geodrone
