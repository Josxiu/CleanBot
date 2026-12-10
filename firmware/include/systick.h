/** @file systick.h
 * @brief Driver de SysTick del Cortex-M0+.
 */
#ifndef SYSTICK_H
#define SYSTICK_H

#include <stdbool.h>
#include <stdint.h>

#define SYSTICK_PERIODO_MAX     (1u << 24)

typedef void (*systick_callback_t)(void);

/** Programa el periodo en ciclos de clk_sys sin iniciar el contador. */
bool systick_configurar(uint32_t ticks);

/** Registra la funcion que se ejecuta en cada interrupcion de SysTick. */
void systick_registrar_callback(systick_callback_t cb);

/** Arranca el contador SysTick con o sin interrupcion. */
void systick_iniciar(bool con_interrupcion);

/** Fija la prioridad de SysTick (0 mas alta a 3 mas baja). */
void systick_fijar_prioridad(uint8_t prioridad);

#endif /* SYSTICK_H */
