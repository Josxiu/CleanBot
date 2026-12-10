/** @file systick.c
 * @brief Driver de SysTick por acceso directo a registros del Cortex-M0+.
 */
#include "systick.h"

#include <stddef.h>
#include "hardware/structs/systick.h"
#include "hardware/regs/m0plus.h"
#include "hardware/regs/addressmap.h"

#define SHPR3 (*(volatile uint32_t *)(PPB_BASE + M0PLUS_SHPR3_OFFSET))

static volatile systick_callback_t callback = NULL;

bool systick_configurar(uint32_t ticks) {
    if (ticks == 0u || ticks > SYSTICK_PERIODO_MAX) {
        return false;
    }
    systick_hw->csr = 0u;
    systick_hw->rvr = (ticks - 1u) & M0PLUS_SYST_RVR_RELOAD_BITS;
    systick_hw->cvr = 0u;
    return true;
}

void systick_registrar_callback(systick_callback_t cb) {
    callback = cb;
}

void systick_iniciar(bool con_interrupcion) {
    uint32_t csr = M0PLUS_SYST_CSR_CLKSOURCE_BITS | M0PLUS_SYST_CSR_ENABLE_BITS;
    if (con_interrupcion) {
        csr |= M0PLUS_SYST_CSR_TICKINT_BITS;
    }
    systick_hw->cvr = 0u;
    systick_hw->csr = csr;
}

void systick_fijar_prioridad(uint8_t prioridad) {
    if (prioridad > 3u) {
        prioridad = 3u;
    }
    SHPR3 = (SHPR3 & ~M0PLUS_SHPR3_PRI_15_BITS)
          | ((uint32_t)prioridad << M0PLUS_SHPR3_PRI_15_LSB);
}

/** Manejador de la excepcion SysTick (simbolo debil del SDK). */
void isr_systick(void) {
    systick_callback_t cb = callback;
    if (cb != NULL) {
        cb();
    }
}
