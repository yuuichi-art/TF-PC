#ifndef GEODRONE_JUEZ_HPP
#define GEODRONE_JUEZ_HPP

#include "../escenario/Escenario.hpp"
#include "../solvers/SolverMision.hpp"
#include "../solvers/Ruta.hpp"

#include <ostream>
#include <string>
#include <vector>

namespace geodrone {

/**
 * @brief Resultado de verificar una ruta: válida, o el primer problema encontrado.
 */
struct ResultadoVerificacion {
    bool valida = true;
    std::string problema;
};

/**
 * @brief Una fila del CSV de resultados: un escenario resuelto con un algoritmo.
 */
struct FilaJuez {
    std::string escenario;
    Categoria categoria = Categoria::SMALL;
    int clientes = 0;                // Clientes del escenario, incluidos los excluidos
    std::string algoritmo;
    std::string veredicto;           // OK, WA, TLE o MLE
    std::string problema;            // Motivo del WA (se muestra en consola, no va al CSV)
    double costo = 0.0;
    int recargas = 0;
    int excluidos = 0;
    double tiempoMs = 0.0;         // Preparación + resolución
    double memoriaMB = 0.0;        // Memoria dinámica pico: preparación o resolución, lo mayor
    double gapMejor = 0.0;         // % sobre la mejor ruta OK del caso; solo con veredicto OK
    double gapCota = 0.0;          // % sobre la cota del árbol de expansión mínima; solo con OK
};

/**
 * @brief Una fila del CSV de escenarios: tamaño, grafo de navegación y red de recarga de un
 * escenario. No depende del algoritmo. Permite comparar escenarios entre sí, por ejemplo el
 * costo de la red mínima de soporte (RF12) o cómo crece el grafo con la entrada.
 */
struct FilaEscenario {
    std::string escenario;
    Categoria categoria = Categoria::SMALL;
    int clientes = 0;
    int estaciones = 0;
    int obstaculos = 0;
    int verticesObstaculos = 0;
    int nodosGrafo = 0;              // Grafo de visibilidad (RF05)
    int aristasGrafo = 0;
    double preparacionMs = 0.0;      // Grafo de visibilidad, matriz de Dijkstra (RF06) y red de recarga
    double bateria = 0.0;
    double autonomiaMinima = 0.0;    // Búsqueda binaria (RF10)
    double costoRedSoporte = 0.0;    // Árbol de expansión mínima de la base y las estaciones (RF12)
    double tramoMaximoRed = 0.0;     // Su arista más larga
    int estacionesCriticas = 0;      // Puntos de articulación de la red de recarga (RF11)
    int excluidosObstaculos = 0;     // Clientes separados de la base (DFS, RF11)
    int excluidosBateria = 0;        // Clientes con 2·dRecarga > B
};

/**
 * @brief Todo lo que produce una ejecución del juez: una fila por ruta y una por escenario.
 */
struct ResultadoBenchmark {
    std::vector<FilaJuez> rutas;
    std::vector<FilaEscenario> escenarios;
};

/**
 * @brief Una fila del ranking de una categoría.
 */
struct FilaRanking {
    Categoria categoria = Categoria::SMALL;
    int posicion = 0;
    std::string algoritmo;
    int casosOk = 0;
    int casos = 0;
    double gapMedio = 0.0;           // Promedio de gapMejor en los casos OK
    double tiempoMedioMs = 0.0;      // Promedio de tiempo en los casos OK
};

/**
 * @brief Juez competitivo y benchmark (RF14), según docs/decisiones.md §5.
 */
namespace Juez {

    /**
     * @brief Verifica una ruta con código independiente de los solvers: recorre la trayectoria
     * exportada con el escenario y la geometría. Del solver solo usa el grafo de misión y la red
     * de recarga, para confirmar las exclusiones. Comprueba que
     * - empieza y termina en la base, y cada punto etiquetado está donde dice el escenario;
     * - ningún punto sale del área (el límite operativo);
     * - ningún tramo cruza un obstáculo;
     * - la batería simulada tramo a tramo nunca baja de 0 (se llena en la base y las estaciones);
     * - cada cliente se visita una vez o está excluido, y cada exclusión es real según el grafo
     *   de misión (separado por obstáculos o con 2·dRecarga > B);
     * - el costo, las recargas y el orden informados coinciden con la trayectoria.
     * Complejidad: O(P · M) con P puntos de la trayectoria y M aristas de obstáculos.
     */
    ResultadoVerificacion verificarRuta(const Escenario& escenario, const SolverMision& solver, const Ruta& ruta);

    /**
     * @brief Veredicto: WA si la ruta no es válida; si es válida, TLE si excede el tiempo,
     * MLE si excede la memoria y OK en otro caso.
     */
    std::string veredictoPara(bool valida, double tiempoMs, double memoriaMB, const LimitesCategoria& limites);

    // Archivos .txt de una carpeta, ordenados por nombre. Vacío si la carpeta no existe.
    std::vector<std::string> buscarEscenarios(const std::string& carpeta);

    /**
     * @brief Ejecuta todos los algoritmos sobre todos los escenarios, de menor a mayor tamaño
     * (el avance en consola va de los casos rápidos a los lentos). El exacto solo corre en Small
     * y en los adversariales. Guarda cada ruta en carpetaRutas y escribe el avance en registro.
     * La memoria de cada ruta es la dinámica que usó su caso por encima de la que ya estaba
     * reservada al empezarlo (UsoMemoria.hpp), así que no depende de lo ejecutado antes.
     * La fila de cada escenario se calcula después de sus rutas, así que no suma a su tiempo
     * ni a su memoria.
     */
    ResultadoBenchmark ejecutar(const std::vector<std::string>& archivosEscenario, const std::string& carpetaRutas,
                                std::ostream& registro);

    /**
     * @brief Ranking por categoría: más casos OK, luego menor gap medio y, con empate, el nombre
     * del algoritmo. El tiempo medio se informa pero no ordena, para que el ranking sea el mismo
     * en cada corrida (el tiempo cambia entre corridas; el costo, no).
     */
    std::vector<FilaRanking> armarRanking(const std::vector<FilaJuez>& filas);

} // namespace Juez

} // namespace geodrone

#endif // GEODRONE_JUEZ_HPP
