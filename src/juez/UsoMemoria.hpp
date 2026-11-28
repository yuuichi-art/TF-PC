#ifndef GEODRONE_USOMEMORIA_HPP
#define GEODRONE_USOMEMORIA_HPP

namespace geodrone {

/**
 * @brief Medición de la memoria dinámica (heap) del programa, para el juez (RF14).
 *
 * UsoMemoria.cpp reemplaza los operadores globales new y delete por versiones que cuentan los
 * bytes reservados y liberados. Así la medición:
 * - es la misma en Windows, Linux y macOS, porque solo usa C++ estándar;
 * - se puede tomar por caso y por algoritmo, reiniciando el pico, sin abrir un proceso nuevo;
 * - cuenta solo lo que el programa pide con new (vectores, cadenas, mapas...), que es donde
 *   viven el grafo, la matriz y las rutas. No incluye la pila ni el código del ejecutable.
 *
 * El programa tiene un solo hilo, así que los contadores no necesitan sincronización.
 *
 * Uso típico, para medir un trabajo:
 *     double inicio = memoriaActualMB();
 *     reiniciarPicoMemoria();
 *     ...trabajo...
 *     double usada = memoriaPicoMB() - inicio;
 */

// Memoria dinámica reservada en este momento, en MB.
double memoriaActualMB();

// Mayor memoria dinámica reservada desde el último reiniciarPicoMemoria(), en MB.
double memoriaPicoMB();

// El pico pasa a ser la memoria actual: lo que se reserve después se mide desde aquí.
void reiniciarPicoMemoria();

} // namespace geodrone

#endif // GEODRONE_USOMEMORIA_HPP
