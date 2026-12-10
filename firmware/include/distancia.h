/** @file distancia.h
 * @brief Driver de bajo nivel VL53L0X: inicializacion y lectura I2C0 por interrupcion.
 */
#ifndef DISTANCIA_H
#define DISTANCIA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hardware/i2c.h"

#define TOF_ADDR        0x29u
#define TOF_MODEL_ID    0xEEu

/** Bandera levantada por isr_i2c_tof al terminar cada fase I2C0. */
extern volatile bool flag_tof_i2c;

typedef enum {
    DIST_EVENTO_NADA = 0,
    DIST_EVENTO_MUESTRA,
    DIST_EVENTO_ERROR
} distancia_evento_t;

typedef struct {
    i2c_inst_t *bus;
    uint8_t     stop_variable;
    const char *etapa;
} distancia_t;

typedef struct {
    uint16_t mm;
    uint8_t  estado_bruto;
    uint32_t espera_us;
    bool     candidata;
} muestra_t;

/** Inicializa el VL53L0X en modo continuo y activa I2C0 por IRQ (solo en iniciar()). */
bool distancia_iniciar(distancia_t *d);

/** Lanza la lectura no bloqueante de 12 bytes desde 0x14 (llamar desde main). */
bool distancia_pedir_lectura(distancia_t *d);

/** Atiende flag_tof_i2c en 2 fases (leer 12 B y escribir 0x0B=0x01) sin bloquear. */
distancia_evento_t distancia_atender_i2c(distancia_t *d, muestra_t *m);

/** Indica si hay una transferencia I2C0 en curso. */
bool distancia_ocupado(void);

/** Deshabilita la interrupcion I2C del ToF y libera el estado interno. */
void distancia_deshabilitar_irq(distancia_t *d);

#endif /* DISTANCIA_H */
