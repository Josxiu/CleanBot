/** @file succion.c
 * @brief Subsistema de succion: ventilador por PWM en GP_SUCCION con transistor (RF-06 la apaga en seguridad).
 */
#include "succion.h"
#include "config.h"

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"

#define PWM_TOPE    4999u       /**< 5000 pasos de ciclo util */

static bool permitida = true;   /**< al arrancar prende sola cuando el robot empiece a limpiar */
static bool encendida = false;
static bool andaba = false;
static uint32_t inicio_ms = 0u; /**< momento en que empezo a andar */

static void fijar(bool prender) {
    encendida = prender;
    pwm_set_gpio_level(GP_SUCCION, prender ? (PWM_TOPE + 1u) * SUCCION_CICLO_UTIL / 100u : 0u);
}

void succion_iniciar(void) {
    gpio_set_drive_strength(GP_SUCCION, GPIO_DRIVE_STRENGTH_12MA);  /* mas corriente de base */
    gpio_pull_down(GP_SUCCION);     /* transistor apagado mientras el pin no maneja */
    gpio_set_function(GP_SUCCION, GPIO_FUNC_PWM);
    const uint tajada = pwm_gpio_to_slice_num(GP_SUCCION);
    pwm_set_clkdiv(tajada, (float)clock_get_hz(clk_sys) / (float)(SUCCION_PWM_HZ * (PWM_TOPE + 1u)));
    pwm_set_wrap(tajada, PWM_TOPE);
    pwm_set_gpio_level(GP_SUCCION, 0u);
    pwm_set_enabled(tajada, true);
}

void succion_atender(bool andando) {
    const uint32_t ahora_ms = to_ms_since_boot(get_absolute_time());
    if (andando && !andaba) {
        inicio_ms = ahora_ms;       /* empieza a contar el retardo */
    }
    andaba = andando;
    if (!andando || !permitida) {
        if (encendida) {
            fijar(false);
        }
        return;
    }
    if (!encendida && ahora_ms - inicio_ms >= SUCCION_RETARDO_MS) {
        fijar(true);
    }
}

void succion_permitir(bool permitir) {
    permitida = permitir;
    if (!permitir) {
        fijar(false);
    } else {
        inicio_ms = to_ms_since_boot(get_absolute_time()) - SUCCION_RETARDO_MS;  /* si ya anda, prende de una */
    }
}

bool succion_encendida(void) {
    return encendida;
}

bool succion_permitida(void) {
    return permitida;
}
