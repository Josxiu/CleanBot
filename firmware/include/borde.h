/** @file borde.h
 * @brief Subsistema anticaida: 2 x MH Sensor Series (salida digital) muestreados desde el tick de SysTick.
 */
#ifndef BORDE_H
#define BORDE_H

#include <stdbool.h>
#include <stdint.h>

/** Codificado en bits: 1 = izquierdo, 2 = derecho (BORDE_AMBOS = 3). */
typedef enum {
    BORDE_NINGUNO = 0,
    BORDE_IZQ     = 1,
    BORDE_DER     = 2,
    BORDE_AMBOS   = 3
} borde_lado_t;

typedef struct {
    bool     crudo_izq, crudo_der;      /**< ultima lectura interpretada, sin filtrar (true = vacio) */
    bool     vacio_izq, vacio_der;      /**< estado filtrado (true = vacio confirmado) */
    uint32_t eventos_izq, eventos_der;  /**< piso -> vacio confirmados desde el arranque */
} borde_estado_t;

/** Configura los dos pines como entrada. Si un cable se suelta, el pull interno lo lee como vacio. */
void borde_iniciar(void);

/** Muestrea y filtra ambos sensores. Llamar UNA vez por tick de PERIODO_BASE_MS desde main. */
void borde_atender(void);

/** Estado filtrado actual: lados que ven vacio en este instante. */
borde_lado_t borde_lado_actual(void);

/** Lados que pasaron a vacio desde la ultima consulta, mas los que siguen en vacio. Limpia el pendiente. */
borde_lado_t borde_consumir_evento(void);

/** Copia el estado para telemetria o pruebas. */
void borde_obtener_estado(borde_estado_t *out);

#endif /* BORDE_H */
