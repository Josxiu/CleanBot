/* Prueba en placa de traccion: TB6612FNG, encoders por IRQ, PI y deteccion de atasco. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "systick.h"
#include "traccion.h"

#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (250u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;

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

    printf("t=%6lu ms | rpm=(%6.1f,%6.1f) | pwm=(%5.1f,%5.1f) | ds=(%5.2f,%5.2f) mm | %s\n",
           (unsigned long)t_ms, e.rpm_a, e.rpm_b, e.pwm_a, e.pwm_b,
           e.ds_a, e.ds_b, e.atasco ? "ATASCO" : "OK");
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    sleep_ms(2000);

    printf("Prueba traccion: meta=%.0f RPM | Enc A=GP%u/GP%u, Enc B=GP%u/GP%u\n",
           VEL_LIMPIEZA_RPM, PIN_A_ENC_C1, PIN_A_ENC_C2, PIN_B_ENC_C1, PIN_B_ENC_C2);
    printf("Bloquea una rueda manualmente para probar corte por atasco (< 1 s).\n");

    traccion_habilitar(true);
    traccion_fijar_metas(VEL_LIMPIEZA_RPM, VEL_LIMPIEZA_RPM);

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
        }
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
