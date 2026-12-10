/** @file borde.c
 * @brief Subsistema anticaida: 2 x MH Sensor Series (LM393, salida digital) bajo el chasis.
 */
#include "borde.h"
#include "config.h"

#include "pico/stdlib.h"
#include "hardware/gpio.h"

/** Muestras consecutivas necesarias para cambiar el estado filtrado (a PERIODO_BASE_MS cada una). */
#define MUESTRAS_VACIO  ((BORDE_CONFIRMA_VACIO_MS + PERIODO_BASE_MS - 1u) / PERIODO_BASE_MS)
#define MUESTRAS_PISO   ((BORDE_CONFIRMA_PISO_MS + PERIODO_BASE_MS - 1u) / PERIODO_BASE_MS)

typedef struct {
    unsigned pin;
    bool     crudo;         /* lectura actual (true = vacio) */
    bool     vacio;         /* estado filtrado */
    uint32_t cuenta;        /* muestras seguidas distintas del estado filtrado */
    uint32_t eventos;
} sensor_t;

static sensor_t izq, der;
static uint8_t pendiente = 0u;      /**< bits de borde_lado_t con un piso -> vacio sin consumir */

static void iniciar_pin(sensor_t *s, unsigned pin) {
    s->pin = pin;
    s->crudo = false;
    s->vacio = false;
    s->cuenta = 0u;
    s->eventos = 0u;

    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
#if BORDE_NIVEL_VACIO
    gpio_pull_up(pin);      /* cable suelto = 1 = vacio (falla segura) */
#else
    gpio_pull_down(pin);
#endif
}

/** El modulo entrega OUT = BORDE_NIVEL_VACIO cuando no recibe reflejo (no hay piso). */
static bool leer_vacio(unsigned pin) {
    return (gpio_get(pin) ? 1u : 0u) == BORDE_NIVEL_VACIO;
}

/** Filtro por conteo: cambiar de estado exige N muestras seguidas distintas del estado actual.
 * Confirmar vacio es rapido (10 ms); volver a piso es lento (50 ms) para no reanudar por un rebote. */
static void filtrar(sensor_t *s, uint8_t bit) {
    s->crudo = leer_vacio(s->pin);
    if (s->crudo == s->vacio) {
        s->cuenta = 0u;
        return;
    }
    const uint32_t necesarias = s->crudo ? MUESTRAS_VACIO : MUESTRAS_PISO;
    if (++s->cuenta >= necesarias) {
        s->vacio = s->crudo;
        s->cuenta = 0u;
        if (s->vacio) {
            s->eventos++;
            pendiente |= bit;
        }
    }
}

void borde_iniciar(void) {
    iniciar_pin(&izq, PIN_BORDE_IZQ);
    iniciar_pin(&der, PIN_BORDE_DER);
    pendiente = 0u;
}

void borde_atender(void) {
#if BORDE_ACTIVO
    filtrar(&izq, (uint8_t)BORDE_IZQ);
    filtrar(&der, (uint8_t)BORDE_DER);
#endif
}

borde_lado_t borde_lado_actual(void) {
    uint8_t m = 0u;
    if (izq.vacio) {
        m |= (uint8_t)BORDE_IZQ;
    }
    if (der.vacio) {
        m |= (uint8_t)BORDE_DER;
    }
    return (borde_lado_t)m;
}

borde_lado_t borde_consumir_evento(void) {
    const uint8_t m = (uint8_t)(pendiente | (uint8_t)borde_lado_actual());
    pendiente = 0u;
    return (borde_lado_t)m;
}

void borde_obtener_estado(borde_estado_t *out) {
    out->crudo_izq = izq.crudo;
    out->crudo_der = der.crudo;
    out->vacio_izq = izq.vacio;
    out->vacio_der = der.vacio;
    out->eventos_izq = izq.eventos;
    out->eventos_der = der.eventos;
}
