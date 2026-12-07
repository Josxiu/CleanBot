/* Prueba del puente Wi-Fi: trayectoria simulada por UART a la ESP32 y alerta de deposito (PA-05). */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "navegacion.h"
#include "systick.h"
#include "wifi.h"

#define TICKS_WIFI      (WIFI_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_SIM       (1000u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_wifi = false;
static bool flag_sim = false;

static navegacion_estado_t sim = { 0 };

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_wifi = 0u;
    static uint32_t n_sim = 0u;

    if (++n_wifi >= TICKS_WIFI) {
        n_wifi = 0u;
        flag_wifi = true;
    }
    if (++n_sim >= TICKS_SIM) {
        n_sim = 0u;
        flag_sim = true;
    }
}

/* Simula avance y dispara alerta de deposito lleno a los 10 s (evidencia PA-05). */
static void paso_simulacion(void) {
    sim.tiempo_operacion_s++;
    if (sim.tiempo_operacion_s < 10u) {
        sim.modo = MODO_LIMPIEZA;
        sim.alerta = ALERTA_NINGUNA;
        sim.x_mm += 100.0f;
        sim.yaw_deg = 0.0f;
    } else {
        sim.modo = MODO_DEPOSITO_LLENO;
        sim.alerta = ALERTA_DEPOSITO_LLENO;
    }
    wifi_actualizar_estado(&sim);
    printf("t=%lu s | modo=%s | alerta=%s\n",
           (unsigned long)sim.tiempo_operacion_s,
           navegacion_nombre_modo(sim.modo),
           navegacion_nombre_alerta(sim.alerta));
}

static void iniciar(void) {
    stdio_init_all();
    sleep_ms(2000);
    printf("Prueba Wi-Fi por ESP32 (trayectoria simulada, alerta a los 10 s)\n");

    sim.modo = MODO_LIMPIEZA;
    sim.alerta = ALERTA_NINGUNA;
    wifi_actualizar_estado(&sim);

    if (!wifi_iniciar()) {
        printf("ERROR: no hay canal DMA libre para la UART de la ESP32\n");
    }

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_wifi && !flag_sim) {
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
        if (flag_wifi) {
            flag_wifi = false;
            wifi_atender();
        }
        if (flag_sim) {
            flag_sim = false;
            paso_simulacion();
        }
        dormir();
    }
}
