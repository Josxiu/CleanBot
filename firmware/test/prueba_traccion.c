/* Prueba en placa de traccion: barrido de velocidades para medir el PWM de regimen (PI_KFF) y el atasco. */
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "systick.h"
#include "traccion.h"

#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (250u / PERIODO_BASE_MS)
#define PASOS_ESCALON   (3000u / CONTROL_PERIODO_MS)   /* 3 s en cada velocidad */
#define PASOS_PROMEDIO  (1000u / CONTROL_PERIODO_MS)   /* el promedio usa el ultimo segundo */
#define N_ESCALONES     (sizeof(escalones_rpm) / sizeof(escalones_rpm[0]))

static const float escalones_rpm[] = { 45.0f, 30.0f, 20.0f, -20.0f };

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;

static uint32_t escalon = 0u;
static uint32_t pasos = 0u;
static float suma_pwm_a = 0.0f, suma_pwm_b = 0.0f;
static float suma_rpm_a = 0.0f, suma_rpm_b = 0.0f;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_rep = 0u;

    if (++n_ctrl >= TICKS_CONTROL) {
        n_ctrl = 0u;
        flag_control = true;
    }
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static void imprimir_reporte(void) {
    traccion_estado_t e;
    traccion_obtener_estado(&e);
    const uint32_t t_ms = ticks_5ms * PERIODO_BASE_MS;

    printf("t=%6lu ms | meta=(%5.1f,%5.1f) | rpm=(%6.1f,%6.1f) | pwm=(%5.1f,%5.1f) | %s\n",
           (unsigned long)t_ms, e.meta_a, e.meta_b, e.rpm_a, e.rpm_b, e.pwm_a, e.pwm_b,
           e.atasco ? "ATASCO" : (e.signo_incorrecto ? "SIGNO" : "OK"));
}

/* PWM y RPM promedio del ultimo segundo de cada rueda, y su cociente para PI_KFF. */
static void imprimir_regimen(float meta) {
    const float pwm_a = suma_pwm_a / (float)PASOS_PROMEDIO;
    const float pwm_b = suma_pwm_b / (float)PASOS_PROMEDIO;
    const float rpm_a = suma_rpm_a / (float)PASOS_PROMEDIO;
    const float rpm_b = suma_rpm_b / (float)PASOS_PROMEDIO;
    const float kff_a = (fabsf(rpm_a) > 1.0f) ? pwm_a / rpm_a : 0.0f;
    const float kff_b = (fabsf(rpm_b) > 1.0f) ? pwm_b / rpm_b : 0.0f;

    printf("== Regimen a %.0f RPM | A: pwm=%.1f %% rpm=%.1f pwm/rpm=%.3f | B: pwm=%.1f %% rpm=%.1f pwm/rpm=%.3f\n",
           meta, pwm_a, rpm_a, kff_a, pwm_b, rpm_b, kff_b);
}

/* Cada 50 ms: acumula el ultimo segundo del escalon y al terminarlo pasa a la siguiente velocidad. */
static void atender_barrido(void) {
    if (escalon >= N_ESCALONES) {
        return;
    }
    traccion_estado_t e;
    traccion_obtener_estado(&e);
    if (++pasos > PASOS_ESCALON - PASOS_PROMEDIO) {
        suma_pwm_a += e.pwm_a;
        suma_pwm_b += e.pwm_b;
        suma_rpm_a += e.rpm_a;
        suma_rpm_b += e.rpm_b;
    }
    if (pasos < PASOS_ESCALON) {
        return;
    }
    imprimir_regimen(escalones_rpm[escalon]);
    pasos = 0u;
    suma_pwm_a = suma_pwm_b = suma_rpm_a = suma_rpm_b = 0.0f;
    escalon++;
    if (escalon < N_ESCALONES) {
        traccion_fijar_metas(escalones_rpm[escalon], escalones_rpm[escalon]);
    } else {
        traccion_detener();
        traccion_habilitar(false);
        printf("Fin del barrido\n");
    }
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    sleep_ms(2000);

    printf("Prueba traccion: barrido 45, 30, 20 y -20 RPM, 3 s cada uno | Enc A=GP%u/GP%u, Enc B=GP%u/GP%u\n",
           PIN_A_ENC_C1, PIN_A_ENC_C2, PIN_B_ENC_C1, PIN_B_ENC_C2);
    printf("Correr con ruedas al aire y en el piso; frenar una rueda con la mano corta por atasco (< 1 s).\n");

    traccion_habilitar(true);
    traccion_fijar_metas(escalones_rpm[0], escalones_rpm[0]);

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_control && !flag_reporte) {
        __wfi();
    }
    restore_interrupts(estado);
}

int main(void) {
    iniciar();

    while (true) {
        if (flag_tick_5ms) {
            flag_tick_5ms = false;
            atender_tick();
        }
        if (flag_control) {
            flag_control = false;
            traccion_atender();
            atender_barrido();
        }
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
