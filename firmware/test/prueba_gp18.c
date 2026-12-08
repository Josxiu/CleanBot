/* Prueba sencilla del ventilador en GP18 con PWM: 1 minuto encendido a ~3,7 V y luego apagado (fuente 2 x 3,7 V). */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"

#define PIN_PRUEBA      18u
#define ENCENDIDO_S     60u         /* tiempo encendido antes de apagar */
#define AVISO_MS        5000u       /* cada cuanto informa por USB */
#define PWM_HZ          25000u      /* 25 kHz: fuera del rango audible, sin pitido */
#define PWM_TOPE        4999u       /* 5000 pasos de ciclo util (divisor 1,0) */
#define CICLO_UTIL      50u         /* 0,50 x 7,4 V = 3,7 V promedio */
#define V_FUENTE        7.4f        /* 2 pilas de 3,7 V en serie */

int main(void) {
    stdio_init_all();

    /* Corriente de base mas fuerte para que el 2N2222 sature mejor. */
    gpio_set_drive_strength(PIN_PRUEBA, GPIO_DRIVE_STRENGTH_12MA);
    gpio_pull_down(PIN_PRUEBA);     /* pull-down interno: base en bajo si el pin queda suelto */
    gpio_set_function(PIN_PRUEBA, GPIO_FUNC_PWM);
    const uint tajada = pwm_gpio_to_slice_num(PIN_PRUEBA);
    pwm_set_clkdiv(tajada, 125000000.0f / (float)(PWM_HZ * (PWM_TOPE + 1u)));
    pwm_set_wrap(tajada, PWM_TOPE);
    pwm_set_gpio_level(PIN_PRUEBA, (PWM_TOPE + 1u) * CICLO_UTIL / 100u);
    pwm_set_enabled(tajada, true);

    /* Encendido durante ENCENDIDO_S, avisando el tiempo que queda. */
    for (uint t = 0u; t < ENCENDIDO_S * 1000u; t += AVISO_MS) {
        printf("GP18 PWM %u %% (~%.1f V con %.1f V), quedan %u s\n",
               CICLO_UTIL, V_FUENTE * CICLO_UTIL / 100.0f, V_FUENTE, ENCENDIDO_S - t / 1000u);
        sleep_ms(AVISO_MS);
    }

    pwm_set_gpio_level(PIN_PRUEBA, 0u);
    while (true) {
        printf("GP18 apagado (fin de la prueba)\n");
        sleep_ms(AVISO_MS);
    }
}
