#include "grafo/RedRecarga.hpp"
#include "grafo/GrafoMision.hpp"
#include "juez/Juez.hpp"
#include "juez/UsoMemoria.hpp"
#include "exportacion/Exportador.hpp"
#include "escenario/GeneradorDatasets.hpp"
#include "escenario/ArchivoEscenario.hpp"
#include "solvers/SolverMision.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace geodrone;

// ---------------------------------------------------------------------------------------------
// Entrada por teclado (decisión del menú, docs/decisiones.md §5)
// ---------------------------------------------------------------------------------------------

// Si la entrada se cierra (por ejemplo, al pasar las respuestas por tubería), se usan los
// valores por defecto y el menú termina en lugar de quedar en un bucle.
bool entradaCerrada = false;

std::string recortar(const std::string& texto) {
    size_t primero = texto.find_first_not_of(" \t\r\n");
    if (primero == std::string::npos) return "";
    size_t ultimo = texto.find_last_not_of(" \t\r\n");
    return texto.substr(primero, ultimo - primero + 1);
}

// Lee una línea completa (las rutas pueden tener espacios). Enter acepta el valor por defecto.
// Con cin.tie(NULL) la pregunta no se mostraría antes de leer: por eso termina en flush.
std::string preguntarTexto(const std::string& pregunta, const std::string& valorPorDefecto) {
    std::cout << "  " << pregunta << " [" << valorPorDefecto << "] > " << std::flush;
    std::string linea;
    if (!std::getline(std::cin, linea)) {
        entradaCerrada = true;
        std::cout << '\n';
        return valorPorDefecto;
    }
    linea = recortar(linea);
    return linea.empty() ? valorPorDefecto : linea;
}

// Pide un entero en [min, max] y repite la pregunta hasta recibir uno válido.
int preguntarNumero(const std::string& pregunta, int valorPorDefecto, int minimo, int maximo) {
    while (true) {
        std::string texto = preguntarTexto(pregunta, std::to_string(valorPorDefecto));
        try {
            size_t usados = 0;
            int valor = std::stoi(texto, &usados);
            if (usados == texto.size() && valor >= minimo && valor <= maximo) return valor;
        } catch (const std::exception&) {
            // Texto que no es un número: se vuelve a preguntar
        }
        if (entradaCerrada) return valorPorDefecto;
        std::cout << "  Valor invalido: escriba un numero entre " << minimo << " y " << maximo << ".\n";
    }
}

// ---------------------------------------------------------------------------------------------
// Presentación
// ---------------------------------------------------------------------------------------------

void imprimirEncabezado() {
    std::cout << "GeoDrone Challenge\n"
              << "USIL | Programacion Competitiva 2026 | Grupo 4\n";
}

void imprimirResumenEscenario(const Escenario& escenario) {
    std::cout << "  " << escenario.nombre << " | " << nombreCategoria(escenario.categoria)
              << " | Semilla " << escenario.semilla << '\n'
              << "  Clientes " << escenario.numClientes() << "  Estaciones " << escenario.numEstaciones()
              << "  Obstaculos " << escenario.numObstaculos() << " ("
              << escenario.totalVerticesObstaculos() << " vertices)\n"
              << "  Autonomia con carga completa: " << escenario.bateria << " unidades de distancia\n";
}

// Lista de etiquetas; si es muy larga muestra el inicio y el final.
void imprimirEtiquetas(const std::vector<std::string>& etiquetas) {
    const size_t primeros = 15, ultimos = 5;
    for (size_t i = 0; i < etiquetas.size(); ++i) {
        if (etiquetas.size() > primeros + ultimos && i == primeros) {
            std::cout << " ... (" << etiquetas.size() - primeros - ultimos << " mas) ...";
            i = etiquetas.size() - ultimos;
        }
        std::cout << ' ' << etiquetas[i];
    }
    std::cout << '\n';
}

void imprimirOrdenVisita(const std::vector<std::string>& orden) {
    constexpr size_t PRIMERAS = 4;
    constexpr size_t ULTIMAS = 3;
    const bool resumido = orden.size() > PRIMERAS + ULTIMAS;

    std::cout << "  Orden de visita (" << orden.size() << " entradas)\n    ";
    for (size_t i = 0; i < orden.size(); ++i) {
        if (i > 0) std::cout << " -> ";
        if (resumido && i == PRIMERAS) {
            std::cout << "... -> ";
            i = orden.size() - ULTIMAS;
        }
        std::cout << (orden[i] == "D0" ? "Base" : orden[i]);
    }
    std::cout << '\n';
    if (resumido) {
        std::cout << "    Secuencia completa en el TXT (seccion ORDER).\n";
    }
}

// ---------------------------------------------------------------------------------------------
// Opción 1: generar datasets
// ---------------------------------------------------------------------------------------------

void generarDatasets() {
    const std::vector<Categoria> categorias = {
        Categoria::SMALL, Categoria::MEDIUM, Categoria::LARGE, Categoria::EXTREME
    };
    constexpr bool INCLUIR_PEOR_CASO = true;
    std::cout << "\nGenerar escenarios\n\n"
              << "  Se crearan archivos TXT de las cuatro categorias y el caso extra extreme_max.\n"
              << "  Los archivos existentes con el mismo nombre se reemplazaran.\n\n"
              << "  Rangos de generacion y limites del juez\n"
              << "  Categoria  Clientes   Estaciones  Obstaculos  Tiempo  Memoria\n";
    for (Categoria c : categorias) {
        RangosCategoria rangos = GeneradorDatasets::rangosDe(c);
        LimitesCategoria limites = limitesDe(c);
        std::cout << "  " << std::left << std::setw(10) << nombreCategoria(c)
                  << std::right << std::setw(5) << rangos.minClientes
                  << "-" << std::left << std::setw(6) << rangos.maxClientes
                  << std::right << std::setw(5) << rangos.minEstaciones
                  << "-" << std::left << std::setw(6) << rangos.maxEstaciones
                  << std::right << std::setw(5) << rangos.minObstaculos
                  << "-" << std::left << std::setw(6) << rangos.maxObstaculos
                  << std::right << std::setw(4) << limites.limiteTiempoSegundos << " s"
                  << std::setw(6) << limites.limiteMemoriaMB << " MB\n";
    }

    std::cout << "\n  Pulsa Enter para usar el valor entre corchetes.\n";
    std::string carpeta = preguntarTexto("Ruta de la carpeta de destino", "data/generated");
    int semillas = preguntarNumero("Cuantos escenarios por categoria (1-50)", 5, 1, 50);
    std::cout << "  Generando " << categorias.size() * semillas + INCLUIR_PEOR_CASO
              << " escenarios en " << carpeta << "...\n" << std::flush;

    std::vector<std::string> archivos =
        GeneradorDatasets::generarConjuntoBenchmark(carpeta, semillas, INCLUIR_PEOR_CASO);
    for (const std::string& archivo : archivos) {
        imprimirResumenEscenario(ArchivoEscenario::cargar(archivo));
    }
    std::cout << "  " << archivos.size() << " escenarios guardados en " << carpeta << "\n";
}

// ---------------------------------------------------------------------------------------------
// Opción 2: resolver un escenario
// ---------------------------------------------------------------------------------------------

const char* etiquetaAlgoritmo(Algoritmo algoritmo) {
    switch (algoritmo) {
        case Algoritmo::BRANCH_AND_BOUND: return "Branch and Bound (exacto)";
        case Algoritmo::VECINO_MAS_CERCANO: return "Vecino mas cercano";
        case Algoritmo::DOS_APROXIMACION: return "2-aproximacion";
        case Algoritmo::VECINO_MAS_CERCANO_2OPT: return "Vecino mas cercano + 2-opt";
        case Algoritmo::DOS_APROXIMACION_2OPT: return "2-aproximacion + 2-opt";
        case Algoritmo::BUSQUEDA_LOCAL_ITERADA: return "Busqueda local iterada";
    }
    return "Algoritmo desconocido";
}

const char* descripcionAlgoritmo(Algoritmo algoritmo) {
    switch (algoritmo) {
        case Algoritmo::BRANCH_AND_BOUND: return "busca la mejor ruta del modelo; solo para casos pequenos.";
        case Algoritmo::VECINO_MAS_CERCANO: return "elige el cliente pendiente mas cercano.";
        case Algoritmo::DOS_APROXIMACION: return "ordena las visitas con un arbol de conexiones cortas.";
        case Algoritmo::VECINO_MAS_CERCANO_2OPT:
        case Algoritmo::DOS_APROXIMACION_2OPT: return "reordena tramos para acortar el recorrido.";
        case Algoritmo::BUSQUEDA_LOCAL_ITERADA: return "prueba variantes y compara la distancia con recargas.";
    }
    return "";
}

void imprimirExcluidos(const std::vector<ClienteExcluido>& excluidos) {
    std::vector<std::string> porObstaculos, porBateria;
    for (const ClienteExcluido& cliente : excluidos) {
        if (cliente.motivo == "OBSTACLES") {
            porObstaculos.push_back(cliente.etiqueta);
        } else {
            porBateria.push_back(cliente.etiqueta);
        }
    }
    std::cout << "  Clientes excluidos: " << excluidos.size() << '\n';
    if (!porObstaculos.empty()) {
        std::cout << "    Por obstaculos (" << porObstaculos.size() << "):";
        imprimirEtiquetas(porObstaculos);
    }
    if (!porBateria.empty()) {
        std::cout << "    Por bateria (" << porBateria.size() << "):";
        imprimirEtiquetas(porBateria);
    }
}

void resolverEscenario() {
    std::cout << "\nResolver un escenario\n\n";
    std::string archivo = preguntarTexto("Archivo de escenario", "data/generated/small_1.txt");
    Escenario escenario = ArchivoEscenario::cargar(archivo);
    std::cout << '\n';
    imprimirResumenEscenario(escenario);

    // Memoria del caso, medida como en el juez: lo que se reserva por encima de lo que ya había.
    double memoriaInicio = memoriaActualMB();
    reiniciarPicoMemoria();
    SolverMision solver(escenario);

    // Opciones 1..count; el exacto solo está disponible con pocos clientes atendibles.
    const std::vector<Algoritmo>& algoritmos = todosLosAlgoritmos();
    int cantidad = static_cast<int>(algoritmos.size());
    auto disponible = [&](int opcion) {
        return algoritmos[opcion - 1] != Algoritmo::BRANCH_AND_BOUND || solver.admiteExacto();
    };
    std::cout << "\n  Algoritmos\n";
    for (int opcion = 1; opcion <= cantidad; ++opcion) {
        Algoritmo algoritmo = algoritmos[opcion - 1];
        std::cout << "    " << opcion << "  " << etiquetaAlgoritmo(algoritmo) << '\n'
                  << "       " << (disponible(opcion) ? descripcionAlgoritmo(algoritmo)
                                                      : "No disponible para este escenario.") << '\n';
    }
    std::cout << '\n';
    // El valor por defecto siempre está disponible (el exacto o la búsqueda local iterada), así que el
    // bucle termina aunque se cierre la entrada: preguntarNumero devuelve entonces ese valor.
    int opcionPorDefecto = solver.admiteExacto() ? 1 : cantidad;
    int eleccion = preguntarNumero("Elegir algoritmo", opcionPorDefecto, 1, cantidad);
    while (!disponible(eleccion)) {
        std::cout << "  El exacto no esta disponible para este escenario.\n";
        eleccion = preguntarNumero("Elegir algoritmo", opcionPorDefecto, 1, cantidad);
    }

    Algoritmo algoritmo = algoritmos[eleccion - 1];
    Ruta ruta = solver.resolver(algoritmo);
    double memoriaDinamicaMB = memoriaPicoMB() - memoriaInicio;
    LimitesCategoria limites = limitesDe(escenario.categoria);

    std::cout << "\n" << ruta.escenario << " | " << etiquetaAlgoritmo(algoritmo) << "\n\n"
              << std::fixed << std::setprecision(2);
    if (ruta.factible) {
        int atendidos = escenario.numClientes() - static_cast<int>(ruta.excluidos.size());
        std::cout << "  Ruta factible | " << atendidos << " de " << escenario.numClientes()
                  << " clientes atendidos\n"
                  << "  Distancia volada: " << ruta.costo << " unidades   Recargas: " << ruta.recargas << '\n';
        imprimirOrdenVisita(ruta.orden);
    } else {
        std::cout << "  Ruta infactible\n";
    }
    imprimirExcluidos(ruta.excluidos);

    std::cout << "\n  Tiempo total: " << ruta.totalMs() << " ms (limite "
              << static_cast<int>(limites.limiteTiempoSegundos * 1000) << " ms)\n"
              << "    Preparacion " << ruta.preparacionMs << " ms | Resolucion " << ruta.resolucionMs << " ms\n"
              << "  Memoria dinamica pico: " << memoriaDinamicaMB << " MB (limite "
              << static_cast<int>(limites.limiteMemoriaMB) << " MB)\n";

    std::string salida = "output/" + ruta.escenario + "_" + ruta.algoritmo;
    Exportador::guardarRuta(ruta, salida + ".txt");
    Exportador::guardarSvg(escenario, ruta, salida + ".svg");
    std::cout << "\n  Mapa (abrir en el navegador)\n    " << salida << ".svg\n"
              << "  Trayectoria TXT (" << ruta.trayectoria.size() << " puntos)\n    " << salida << ".txt\n";
}

// ---------------------------------------------------------------------------------------------
// Opción 3: juez y benchmark
// ---------------------------------------------------------------------------------------------

void imprimirRanking(const std::vector<FilaRanking>& ranking,
                     const std::vector<FilaEscenario>& escenarios) {
    int categoria = -1;
    for (const FilaRanking& fila : ranking) {
        if (static_cast<int>(fila.categoria) != categoria) {
            categoria = static_cast<int>(fila.categoria);
            auto cantidad = std::count_if(escenarios.begin(), escenarios.end(), [&](const FilaEscenario& escenario) {
                return escenario.categoria == fila.categoria;
            });
            std::cout << "\n  " << nombreCategoria(fila.categoria) << " | " << cantidad
                      << (cantidad == 1 ? " escenario\n" : " escenarios\n")
                      << "    #  Algoritmo                 Casos aprobados   Brecha media  Tiempo medio\n";
        }
        std::string aprobados = std::to_string(fila.casosOk) + " de " + std::to_string(fila.casos);
        std::cout << "    " << fila.posicion << "  " << std::left << std::setw(26) << fila.algoritmo << std::right
                  << std::setw(14) << aprobados;
        if (fila.casosOk > 0) {
            std::cout << std::fixed << std::setprecision(2) << std::setw(13) << fila.gapMedio << " %"
                      << std::setw(12) << fila.tiempoMedioMs << " ms\n";
        } else {
            std::cout << std::setw(15) << "-" << std::setw(15) << "-" << '\n';
        }
    }
}

void ejecutarJuez() {
    std::cout << "\nJuez y benchmark\n\n";
    std::string carpeta = preguntarTexto("Carpeta de escenarios", "data/generated");
    std::string adversariales = preguntarTexto("Incluir los casos de data/adversarial (s/n)", "s");

    std::vector<std::string> archivos = Juez::buscarEscenarios(carpeta);
    if (!adversariales.empty() && (adversariales[0] == 's' || adversariales[0] == 'S')) {
        std::vector<std::string> extra = Juez::buscarEscenarios("data/adversarial");
        archivos.insert(archivos.end(), extra.begin(), extra.end());
    }
    if (archivos.empty()) {
        std::cout << "  No hay escenarios en " << carpeta << ". Usa la opcion 1 para generarlos.\n";
        return;
    }

    const std::string salida = "output/judge";
    std::cout << "  Ejecutando " << archivos.size() << " escenarios de menor a mayor...\n" << std::flush;
    ResultadoBenchmark resultado = Juez::ejecutar(archivos, salida + "/routes", std::cout);
    const std::vector<FilaJuez>& filas = resultado.rutas;
    std::vector<FilaRanking> ranking = Juez::armarRanking(filas);
    Exportador::guardarResultadosCsv(filas, salida + "/results.csv");
    Exportador::guardarRankingCsv(ranking, salida + "/ranking.csv");
    Exportador::guardarEscenariosCsv(resultado.escenarios, salida + "/escenarios.csv");

    int ok = 0, wa = 0, tle = 0, mle = 0;
    for (const FilaJuez& fila : filas) {
        ok += fila.veredicto == "OK";
        wa += fila.veredicto == "WA";
        tle += fila.veredicto == "TLE";
        mle += fila.veredicto == "MLE";
    }
    std::cout << "\n  Escenarios evaluados: " << resultado.escenarios.size()
              << "   Ejecuciones de algoritmos: " << filas.size() << '\n'
              << "  " << ok << " aprobadas (OK), " << wa << " rutas invalidas (WA)\n"
              << "  " << tle << " excedieron el tiempo (TLE), " << mle << " excedieron la memoria (MLE)\n\n"
              << "  Ranking por categoria: mas aprobados, luego menor brecha; empate por nombre.\n"
              << "  Casos aprobados: aprobados de todos los que ejecuto ese algoritmo.\n"
              << "  Brecha media: porcentaje extra de distancia frente a la mejor ruta\n"
              << "  aprobada de cada escenario. Los promedios usan solo casos aprobados.\n";
    imprimirRanking(ranking, resultado.escenarios);
    std::cout << "\n  Resultados en " << salida << "/results.csv, ranking en " << salida
              << "/ranking.csv, escenarios (grafo y red de recarga) en " << salida
              << "/escenarios.csv y rutas en " << salida << "/routes/\n";
}

// ---------------------------------------------------------------------------------------------
// Opción 4: analizar la red de recarga
// ---------------------------------------------------------------------------------------------

// Recorre la red desde la base omitiendo una estación crítica. Las estaciones que
// antes eran alcanzables y ya no se visitan son las que dependen de ella.
// Tiempo O(R^2) y espacio O(R), con R igual al número de estaciones más la base.
std::vector<std::string> estacionesQueSeAislan(const GrafoMision& mision, const RedRecarga& red,
                                              int estacionRetirada) {
    const auto& puntos = red.puntosAlcanzables();
    std::vector<char> visitado(mision.numEstaciones() + 1, false);
    std::vector<int> pendientes = {mision.claveBase()};
    visitado[mision.claveBase()] = true;
    while (!pendientes.empty()) {
        int origen = pendientes.back();
        pendientes.pop_back();
        for (int destino : puntos) {
            if (destino == estacionRetirada || visitado[destino] || !red.enlazados(origen, destino)) continue;
            visitado[destino] = true;
            pendientes.push_back(destino);
        }
    }

    std::vector<std::string> aisladas;
    for (int clave : puntos) {
        if (clave != estacionRetirada && !visitado[clave]) aisladas.push_back(mision.etiqueta(clave));
    }
    return aisladas;
}

void analizarRed() {
    std::cout << "\nRed de recarga\n\n";
    std::string archivo = preguntarTexto("Archivo de escenario", "data/generated/medium_1.txt");
    Escenario escenario = ArchivoEscenario::cargar(archivo);
    imprimirResumenEscenario(escenario);

    // El solver prepara el grafo de misión y la red de recarga, y clasifica a los excluidos.
    SolverMision solver(escenario);
    const GrafoMision& mision = solver.mision();
    const RedRecarga& red = solver.red();
    std::cout << std::fixed << std::setprecision(2);

    // Alcance de la red con la batería del escenario (DFS desde la base).
    std::vector<std::string> sinConexion;
    for (int s = 0; s < mision.numEstaciones(); ++s) {
        int clave = mision.claveEstacion(s);
        if (!red.esAlcanzable(clave)) sinConexion.push_back(mision.etiqueta(clave));
    }
    std::cout << "  Estaciones alcanzables desde la base con la autonomia del escenario: "
              << mision.numEstaciones() - sinConexion.size()
              << " de " << mision.numEstaciones() << '\n';
    if (!sinConexion.empty()) {
        std::cout << "  Sin conexion con la base:";
        imprimirEtiquetas(sinConexion);
    }

    // Estaciones críticas: puntos de articulación (Tarjan).
    const auto criticas = red.estacionesCriticas();
    if (criticas.empty()) {
        std::cout << "  Estaciones criticas: ninguna\n";
    } else {
        std::cout << "  Estaciones criticas: su perdida deja otras sin conexion con la base.\n";
        for (int clave : criticas) {
            std::cout << "    Si falla " << mision.etiqueta(clave) << ", quedan aisladas:";
            imprimirEtiquetas(estacionesQueSeAislan(mision, red, clave));
        }
    }

    // Red mínima de soporte: árbol de expansión mínima entre la base y las estaciones (Prim).
    std::vector<int> nodos;
    ArbolMinimo arbol = RedRecarga::arbolSoporte(mision, nodos);
    std::cout << "\n  Red minima de soporte\n";
    if (nodos.size() <= 1) {
        std::cout << "  No hay estaciones conectables por geometria desde la base.\n";
    } else {
        std::cout << "  Conexiones seleccionadas entre la base y las estaciones (D0 = base).\n"
                  << "  Se calculan por distancia de vuelo, sin aplicar el limite de bateria.\n"
                  << "  Distancia total de las conexiones: " << arbol.costo << " unidades\n"
                  << "  Conexion mas larga: " << arbol.aristaMaxima << " unidades\n\n"
                  << "    Punto A   Punto B   Distancia de vuelo (unidades)\n";
        for (size_t i = 1; i < nodos.size(); ++i) {
            if (arbol.padre[i] < 0) continue;
            int desde = nodos[arbol.padre[i]];
            std::cout << "    " << std::left << std::setw(10) << mision.etiqueta(desde)
                      << std::setw(10) << mision.etiqueta(nodos[i]) << std::right
                      << mision.distancia(desde, nodos[i]) << '\n';
        }
    }

    // Autonomía mínima (búsqueda binaria) frente a la del escenario.
    double minima = RedRecarga::autonomiaMinima(mision);
    std::cout << "\n  Autonomia minima para clientes conectados por geometria: " << minima << " unidades\n"
              << "  Autonomia del escenario: " << escenario.bateria << " unidades\n";

    imprimirExcluidos(solver.excluidos());
}

// ---------------------------------------------------------------------------------------------

int main() {
    // I/O rápido de programación competitiva; las preguntas del menú hacen flush explícito.
    std::ios_base::sync_with_stdio(false);
    std::cin.tie(NULL);

    imprimirEncabezado();
    while (true) {
        std::cout << "\n  1  Generar escenarios\n"
                  << "  2  Resolver un escenario\n"
                  << "  3  Ejecutar juez y benchmark\n"
                  << "  4  Analizar red de recarga\n"
                  << "  0  Salir\n\n";
        int opcion = preguntarNumero("Opcion", 0, 0, 4);
        if (opcion == 0) break;
        // Cada opción empieza con el formato normal de números: las otras dejan std::fixed activo.
        std::cout << std::defaultfloat << std::setprecision(6);
        try {
            if (opcion == 1) generarDatasets();
            if (opcion == 2) resolverEscenario();
            if (opcion == 3) ejecutarJuez();
            if (opcion == 4) analizarRed();
        } catch (const std::exception& error) {
            std::cout << "  [ERROR] " << error.what() << '\n';
        }
        if (entradaCerrada) break;
    }
    return 0;
}
