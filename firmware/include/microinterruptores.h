/** @file microinterruptores.h
 * @brief Microinterruptores por polling: boton_atender() en cada tick de 5 ms, sin IRQ ni alarmas.
 */
#ifndef MICROINTERRUPTORES_H
#define MICROINTERRUPTORES_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned pin;
    uint8_t  umbral;        /**< ticks seguidos para aceptar un cambio (antirrebote) */
    uint8_t  cuenta;
    bool     nivel_activo;  /**< nivel que significa "pulsado": 0 normalmente abierto, 1 cerrado */
    bool     presionado;    /**< estado filtrado */
    bool     bandera;       /**< pulsacion confirmada sin consumir */
} boton_t;

/** Configura el pin con pull-up interno; el estado inicial no genera evento. */
void boton_iniciar(boton_t *b, unsigned pin, bool nivel_activo, uint8_t umbral_ticks);

/** Muestrea y filtra el pin. Llamar una vez por tick de PERIODO_BASE_MS. */
void boton_atender(boton_t *b);

/** true si hubo una pulsacion nueva; limpia la bandera. */
bool boton_fue_presionado(boton_t *b);

/** Estado filtrado actual (true = pulsado). */
bool boton_esta_presionado(const boton_t *b);

#endif /* MICROINTERRUPTORES_H */
