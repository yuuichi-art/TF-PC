#ifndef GEODRONE_ARCHIVOESCENARIO_HPP
#define GEODRONE_ARCHIVOESCENARIO_HPP

#include "Escenario.hpp"

#include <fstream>
#include <istream>
#include <ostream>
#include <string>

namespace geodrone {

/**
 * @brief Lectura y escritura de escenarios en TXT con etiquetas en orden fijo (docs/decisiones.md §6):
 * NAME, CATEGORY, SEED, AREA, BATTERY, DEPOT, STATIONS, CLIENTS y OBSTACLES.
 *
 * Complejidad: O(T) en tiempo y espacio, donde T es la cantidad de valores del archivo.
 */
namespace ArchivoEscenario {

    /**
     * @brief Lee un escenario desde un flujo.
     * Lanza std::runtime_error con la línea y lo que se esperaba si el contenido no es válido.
     * También es un error un punto fuera de AREA (el límite operativo) o la base dentro de un
     * obstáculo; una estación o un cliente dentro de un obstáculo se acepta y queda aislado.
     *
     * Precondiciones que no se validan, porque comprobarlas costaría más que el caso que evitan:
     * - Coordenadas enteras o con pocos decimales en un rango acotado (docs/decisiones.md §2): la
     *   tolerancia EPS es absoluta, así que con escalas muy chicas los giros casi colineales se
     *   tomarían como colineales.
     * - Polígonos simples: con un polígono que se corta a sí mismo, punto en polígono sigue la
     *   regla par-impar y el interior puede no ser el que se quería dibujar.
     */
    Escenario leer(std::istream& entrada);

    /**
     * @brief Lee un escenario desde un archivo. El mensaje de error incluye la ruta del archivo.
     */
    Escenario cargar(const std::string& ruta);

    /**
     * @brief Escribe un escenario en el mismo formato que leer() acepta.
     * Lanza std::invalid_argument si el nombre está vacío o tiene espacios o comas.
     */
    void escribir(const Escenario& escenario, std::ostream& salida);

    /**
     * @brief Guarda un escenario en un archivo, creando las carpetas que falten.
     * Lanza std::invalid_argument si el nombre no es válido y std::runtime_error si no se
     * puede escribir.
     */
    void guardar(const Escenario& escenario, const std::string& ruta);

    /**
     * @brief Crea el archivo para escribir, con las carpetas que falten. Lanza std::runtime_error
     * si no se puede. La usan también las exportaciones de rutas, CSV y SVG.
     */
    std::ofstream abrirParaEscribir(const std::string& ruta);

} // namespace ArchivoEscenario

} // namespace geodrone

#endif // GEODRONE_ARCHIVOESCENARIO_HPP
