/* Programa principal del CleanBot: Polling + Interrupciones estricto con __wfi(). */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "imu.h"
#include "navegacion.h"
#include "systick.h"
#include "traccion.h"
#include "wifi.h"

#define TICKS_CONTROL       (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_WIFI          (WIFI_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_TELEMETRIA    (TELEMETRIA_PERIODO_MS / PERIODO_BASE_MS)

/* Unicas variables tocadas por isr_systick. */
static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;

/* Banderas de tareas periodicas despachadas desde main. */
static bool flag_control = false;
static bool flag_wifi = false;
static bool flag_telemetria = false;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_wifi = 0u;
    static uint32_t n_tel = 0u;

    imu_pedir_lectura();
    if (++n_ctrl >= TICKS_CONTROL) {
        n_ctrl = 0u;
        flag_control = true;
    }
    if (++n_wifi >= TICKS_WIFI) {
        n_wifi = 0u;
        flag_wifi = true;
    }
    if (++n_tel >= TICKS_TELEMETRIA) {
        n_tel = 0u;
        flag_telemetria = true;
    }
}

static void paso_control(void) {
    navegacion_estado_t est;
    traccion_atender();
    navegacion_atender();
    navegacion_obtener_estado(&est);
    wifi_actualizar_estado(&est);
}

static void imprimir_telemetria(void) {
    navegacion_estado_t est;
    navegacion_obtener_estado(&est);
    const uint32_t t_ms = ticks_5ms * PERIODO_BASE_MS;

    printf("%lu,%.1f,%.1f,%.2f,%s,%s\n",
           (unsigned long)t_ms, est.x_mm, est.y_mm, est.yaw_deg,
           navegacion_nombre_modo(est.modo),
           navegacion_nombre_alerta(est.alerta));
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    navegacion_iniciar();
    /* Integracion futura: iniciar boton/LED/buzzer, parachoques, ToF y succion. */

    sleep_ms(500);
    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X).\n", MPU_WHO_AM_I);
        sleep_ms(1000);
    }

    (void)wifi_iniciar();
    printf("t_ms,x_mm,y_mm,yaw_deg,modo,alerta\n");

    traccion_habilitar(true);
    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_imu_lista && !flag_control && !flag_wifi && !flag_telemetria) {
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
        if (flag_imu_lista) {
            flag_imu_lista = false;
            imu_atender();
        }
        /* Integracion futura: if (flag_boton) / if (flag_parachoques) / if (flag_tof) */
        if (flag_control) {
            flag_control = false;
            paso_control();
        }
        if (flag_wifi) {
            flag_wifi = false;
            wifi_atender();
        }
        if (flag_telemetria) {
            flag_telemetria = false;
            imprimir_telemetria();
        }
        dormir();
    }
}
