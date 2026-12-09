/* Prueba en placa de motores y ventilador juntos (sin IMU, ToF ni sensores): secuencia por fases. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "succion.h"
#include "systick.h"
#include "traccion.h"

#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (500u / PERIODO_BASE_MS)

typedef struct {
    uint32_t    hasta_ms;   /* la fase dura hasta este instante desde el arranque */
    float       rpm;        /* meta de ambas ruedas: + adelante, - atras, 0 quieto */
    bool        ventilador;
    const char *nombre;
} fase_t;

static const fase_t fases[] = {
    {  3000u,  0.0f,              false, "quieto" },
    {  8000u,  VEL_LIMPIEZA_RPM,  false, "adelante, ventilador apagado" },
    { 13000u,  VEL_LIMPIEZA_RPM,  true,  "adelante, ventilador encendido" },
    { 17000u, -VEL_RETROCESO_RPM, true,  "atras, ventilador encendido" },
    { 20000u,  0.0f,              false, "quieto, todo apagado" },
    { 25000u,  VEL_LIMPIEZA_RPM,  true,  "adelante, ventilador encendido" },
};
#define N_FASES (sizeof(fases) / sizeof(fases[0]))

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;
static uint32_t fase = 0u;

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

/* Aplica la fase actual a ruedas y ventilador. */
static void aplicar_fase(void) {
    if (fase >= N_FASES) {
        traccion_detener();
        succion_permitir(false);
        printf("Fin de la prueba: motores y ventilador apagados\n");
        return;
    }
    if (fases[fase].rpm == 0.0f) {
        traccion_detener();
    } else {
        traccion_fijar_metas(fases[fase].rpm, fases[fase].rpm);
    }
    succion_permitir(fases[fase].ventilador);
    printf("Fase %lu: %s\n", (unsigned long)(fase + 1u), fases[fase].nombre);
}

static void paso_control(void) {
    const uint32_t t_ms = ticks_5ms * PERIODO_BASE_MS;
    if (fase < N_FASES && t_ms >= fases[fase].hasta_ms) {
        fase++;
        aplicar_fase();
    }
    traccion_atender();
    succion_atender(true);  /* el ventilador lo decide succion_permitir() de cada fase */
}

static void imprimir_reporte(void) {
    traccion_estado_t e;
    traccion_obtener_estado(&e);
    printf("t=%6lu ms | rpm=(%6.1f,%6.1f) | pwm=(%5.1f,%5.1f) | ventilador=%s | %s\n",
           (unsigned long)(ticks_5ms * PERIODO_BASE_MS), e.rpm_a, e.rpm_b, e.pwm_a, e.pwm_b,
           succion_encendida() ? "ON" : "OFF", e.atasco ? "ATASCO" : "OK");
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    succion_iniciar();
    succion_permitir(false);    /* arranca con el ventilador apagado */
    sleep_ms(500);

    printf("Prueba motores + ventilador: %.0f RPM adelante, %.0f RPM atras, ventilador %u %% en GP%u\n",
           VEL_LIMPIEZA_RPM, VEL_RETROCESO_RPM, SUCCION_CICLO_UTIL, GP_SUCCION);
    traccion_habilitar(true);
    aplicar_fase();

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
            paso_control();
        }
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
