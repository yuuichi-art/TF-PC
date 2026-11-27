#include "UsoMemoria.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <new>

namespace geodrone {

namespace {

// Cada bloque lleva delante una cabecera con su tamaño, para poder descontarlo al liberarlo
// (operator delete no siempre recibe el tamaño). La cabecera mide alignof(max_align_t) bytes
// para que el bloque que se entrega quede tan bien alineado como lo dejaría malloc.
constexpr std::size_t CABECERA = alignof(std::max_align_t);
const double BYTES_POR_MB = 1024.0 * 1024.0;

std::size_t bytesActuales = 0;
std::size_t bytesPico = 0;

void* reservar(std::size_t bytes) {
    void* bloque = std::malloc(bytes + CABECERA);
    if (bloque == nullptr) throw std::bad_alloc();
    *static_cast<std::size_t*>(bloque) = bytes;
    bytesActuales += bytes;
    bytesPico = std::max(bytesPico, bytesActuales);
    return static_cast<char*>(bloque) + CABECERA;
}

void liberar(void* puntero) noexcept {
    if (puntero == nullptr) return;
    void* bloque = static_cast<char*>(puntero) - CABECERA;
    bytesActuales -= *static_cast<std::size_t*>(bloque);
    std::free(bloque);
}

} // namespace

double memoriaActualMB() {
    return static_cast<double>(bytesActuales) / BYTES_POR_MB;
}

double memoriaPicoMB() {
    return static_cast<double>(bytesPico) / BYTES_POR_MB;
}

void reiniciarPicoMemoria() {
    bytesPico = bytesActuales;
}

} // namespace geodrone

// Reemplazo de los operadores globales (permitido por el estándar). Las versiones nothrow,
// que no se definen aquí, llaman por defecto a estas.
void* operator new(std::size_t bytes) { return geodrone::reservar(bytes); }
void* operator new[](std::size_t bytes) { return geodrone::reservar(bytes); }
void operator delete(void* puntero) noexcept { geodrone::liberar(puntero); }
void operator delete[](void* puntero) noexcept { geodrone::liberar(puntero); }
void operator delete(void* puntero, std::size_t) noexcept { geodrone::liberar(puntero); }
void operator delete[](void* puntero, std::size_t) noexcept { geodrone::liberar(puntero); }
