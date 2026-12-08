/* Prueba del puente Wi-Fi: recorrido simulado (zigzag, ToF, obstaculo, borde, deposito) y ordenes remotas. */
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "navegacion.h"
#include "systick.h"
#include "wifi.h"

#define TICKS_WIFI      (WIFI_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_SIM       (100u / PERIODO_BASE_MS)   /* paso de simulacion cada 100 ms */
#define SIM_AVANCE_MM   15.0f                       /* 150 mm/s */
#define SIM_GIRO_DEG    9.0f                        /* 90 grados por segundo */
#define SIM_CARRIL_MM   1400.0f
#define SIM_PASO_MM     200.0f
#define SIM_PASO_OBST   150u                        /* obstaculo a los 15 s */
#define SIM_PASO_BORDE  400u                        /* borde a los 40 s */
#define SIM_PAUSA       20u                         /* 2 s detenido en cada evento */
#define SIM_FIN_S       90u                         /* deposito lleno a los 90 s */

typedef enum { TRAMO_CARRIL, TRAMO_GIRO1, TRAMO_PASO, TRAMO_GIRO2 } tramo_t;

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

static tramo_t tramo;
static float recorrido, girado, sentido;
static uint32_t pasos, pausa;

/* Avanza d mm en la direccion del rumbo actual. */
static void avanzar(float d) {
    sim.x_mm += d * cosf(sim.yaw_deg * RAD_POR_GRADO);
    sim.y_mm += d * sinf(sim.yaw_deg * RAD_POR_GRADO);
}

/* Empieza el recorrido desde el origen (como navegacion_iniciar_zigzag). */
static void arrancar(void) {
    sim.x_mm = sim.y_mm = sim.yaw_deg = 0.0f;
    sim.tiempo_operacion_s = 0u;
    tramo = TRAMO_CARRIL;
    recorrido = girado = 0.0f;
    sentido = 1.0f;
    pasos = pausa = 0u;
    sim.modo = MODO_LIMPIEZA;
}

/* Ordenes remotas: cualquier recorrido arranca el zigzag simulado. */
static void al_recibir_orden(char orden) {
    printf("Orden remota: %c\n", orden);
    if ((orden == 'B' || orden == 'Z' || orden == 'L') && sim.modo == MODO_REPOSO) {
        arrancar();
    } else if (orden == 'D' && sim.modo != MODO_DEPOSITO_LLENO) {
        sim.modo = MODO_REPOSO;
        pausa = 0u;
    } else if (orden == 'R') {
        sim.modo = MODO_REPOSO;
        sim.alerta = ALERTA_NINGUNA;
        sim.tiempo_operacion_s = 0u;
    }
}

/* Un paso de 100 ms del recorrido en zigzag con eventos programados. */
static void paso_simulacion(void) {
    static uint32_t n_print = 0u;

    if (++n_print >= 10u) {
        n_print = 0u;
        printf("t=%lu s | modo=%s | alerta=%s | x=%.0f y=%.0f yaw=%.0f | tof=%u\n",
               (unsigned long)sim.tiempo_operacion_s, navegacion_nombre_modo(sim.modo),
               navegacion_nombre_alerta(sim.alerta), sim.x_mm, sim.y_mm, sim.yaw_deg,
               (unsigned)sim.distancia_mm);
    }
    if (sim.modo == MODO_REPOSO || sim.modo == MODO_DEPOSITO_LLENO) {
        wifi_actualizar_estado(&sim);
        return;
    }
    pasos++;
    sim.tiempo_operacion_s = pasos / 10u;
    if (sim.tiempo_operacion_s >= SIM_FIN_S) {
        sim.modo = MODO_DEPOSITO_LLENO;
        sim.alerta = ALERTA_DEPOSITO_LLENO;
    } else if (pausa > 0u) {
        if (--pausa == 0u) {
            sim.modo = MODO_LIMPIEZA;
            sim.alerta = ALERTA_NINGUNA;
            sim.estado_tof = TOF_LIBRE;
        }
    } else if (pasos == SIM_PASO_OBST) {
        sim.modo = MODO_EVASION;   /* evasion normal: sin alerta (las alertas son fallas) */
        sim.estado_tof = TOF_OBSTACULO;
        sim.distancia_mm = 90u;
        pausa = SIM_PAUSA;
    } else if (pasos == SIM_PASO_BORDE) {
        sim.modo = MODO_BORDE;
        sim.alerta = ALERTA_BORDE;
        pausa = SIM_PAUSA;
    } else if (tramo == TRAMO_CARRIL || tramo == TRAMO_PASO) {
        const float largo = (tramo == TRAMO_CARRIL) ? SIM_CARRIL_MM : SIM_PASO_MM;
        avanzar(SIM_AVANCE_MM);
        recorrido += SIM_AVANCE_MM;
        sim.distancia_mm = (uint16_t)(largo - recorrido + 100.0f);   /* el ToF ve la pared del fondo */
        if (recorrido >= largo) {
            tramo = (tramo == TRAMO_CARRIL) ? TRAMO_GIRO1 : TRAMO_GIRO2;
            girado = 0.0f;
        }
    } else {
        sim.yaw_deg += sentido * SIM_GIRO_DEG;
        girado += SIM_GIRO_DEG;
        sim.distancia_mm = 500u;
        if (girado >= 90.0f) {
            recorrido = 0.0f;
            if (tramo == TRAMO_GIRO1) {
                tramo = TRAMO_PASO;
            } else {
                tramo = TRAMO_CARRIL;
                sentido = -sentido;   /* el siguiente carril gira al otro lado */
            }
        }
    }
    wifi_actualizar_estado(&sim);
}

static void iniciar(void) {
    stdio_init_all();
    sleep_ms(2000);
    printf("Prueba Wi-Fi por ESP32: espera una orden (B, Z o L) y simula el zigzag; D detiene, R restablece\n");

    if (!wifi_iniciar()) {
        printf("ERROR: no hay canal DMA libre para la UART de la ESP32\n");
    }
    wifi_registrar_orden(al_recibir_orden);
    sim.modo = MODO_REPOSO;
    sim.alerta = ALERTA_NINGUNA;
    sim.estado_tof = TOF_LIBRE;
    sim.distancia_mm = 500u;
    wifi_actualizar_estado(&sim);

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
