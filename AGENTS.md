# GeoDrone Challenge

Proyecto de Programación Competitiva en C++17. El motor planifica rutas para un dron con obstáculos y autonomía limitada. El código debe ser fácil de mantener y de explicar durante la exposición.

## Antes de cambiar código

- Consulta el [README](README.md) para conocer los módulos y cómo ejecutar el programa, y [las decisiones de diseño](docs/decisiones.md) para revisar el modelo de misión, las restricciones, la nomenclatura y los formatos.
- Identifica el comportamiento que pide la tarea y revisa su implementación, sus pruebas y los cambios locales. Si el código y la documentación discrepan, señala la diferencia y comprueba el comportamiento antes de modificar el contrato.
- Mantén el cambio acotado. Si una corrección requiere cambiar una regla de la misión, la función de costo o la compatibilidad de un formato, explica el impacto y las alternativas antes de ampliar el alcance.

## Código legible y suficiente

- Escribe para un compañero que sabe C++ y abre el módulo por primera vez. El flujo debe permitir seguir qué se calcula, qué condición decide el siguiente paso y cómo se informa un fallo.
- Usa nombres del dominio, como `bateriaRestante`, `clientesAtendibles` y `distanciaARecarga`. Usa identificadores en español sin tildes ni ñ, `PascalCase` para tipos, `camelCase` para funciones y variables y mayúsculas para constantes. Conserva los términos técnicos y los nombres establecidos en los formatos de archivo.
- Elige la solución más sencilla que cubra el requisito completo. Usa las estructuras existentes y extrae una función si su nombre aclara una regla, evita duplicarla o facilita probarla. Añade capas, clases o dependencias solo cuando resuelvan una necesidad concreta.
- Trata explícitamente los casos límite que afecten al resultado. Por ejemplo, para decidir si un tramo es viable por batería, comprueba también si al llegar queda autonomía para alcanzar una recarga. Conserva las comprobaciones relevantes al simplificar el código.
- Mantén C++17 y reutiliza la STL. Implementa en el proyecto los algoritmos que exige el curso. Respeta la separación actual entre entrada de escenarios, geometría, grafos, solvers, juez y exportación.

## Comentarios que ayudan a sustentar

- Escribe los comentarios en español. Explica el motivo de una decisión, las precondiciones de una función o qué propiedad mantiene el algoritmo. Deja que los nombres y el flujo expliquen las operaciones evidentes.
- Comenta las partes que un integrante necesitaría justificar en la exposición, como una poda, una tolerancia numérica o la condición que hace segura una recarga. Por ejemplo, al documentar una poda, indica por qué su cota no puede descartar una solución mejor.
- Al añadir o cambiar un algoritmo, deja documentados junto a su interfaz o en `docs/decisiones.md` el problema que resuelve, los supuestos, la complejidad temporal y espacial y los límites de su garantía. Distingue entre optimizar el orden geométrico y optimizar la ruta final con recargas.
- Actualiza los comentarios cuando cambie el comportamiento que explican. Mantén los detalles de implementación en un solo lugar y usa enlaces desde la documentación general cuando haga falta.

## Mantenimiento de la documentación

- Como parte de cada tarea, revisa si el cambio afecta a algún archivo `.md` del repositorio. Actualiza los documentos afectados en la misma tarea cuando cambien el comportamiento, las instrucciones de uso, los formatos, las decisiones técnicas, las limitaciones o los resultados verificados. Revisa el `README.md`, `docs/` y los demás Markdown pertinentes según el alcance del cambio.

## Verificación y entrega

- Compila con `cmake --build build` y ejecuta `ctest --test-dir build --output-on-failure`. Si no existe `build`, configúralo con `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`.
- Si corriges un defecto de geometría, batería, optimización o validación, reproduce el caso y comprueba el resultado esperado con coordenadas, costos o veredictos conocidos. Añade una prueba de regresión cuando las existentes no detecten el defecto.
- Si el cambio puede afectar el costo, la factibilidad o el rendimiento, compara los escenarios pertinentes con semillas fijas. Consulta el [protocolo del benchmark](docs/resultados/README.md). Describe qué se midió y conserva la diferencia entre una medición, una cota y una garantía.
- Al cerrar la tarea, indica qué cambió, por qué se eligió ese enfoque y qué comprobaciones se ejecutaron. Identifica cualquier resultado que siga pendiente de verificar.
