/* Prueba en placa de linea recta, solo con traccion: las dos ruedas a 90 RPM fijas.
 * Sin IMU ni navegacion: arranca 5 s despues de encender y para a los 3 m. La posicion
 * sale solo de los encoders y se manda por Wi-Fi para verla en trayectoria_udp.py. */
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "navegacion.h"
#include "systick.h"
#include "traccion.h"
#include "wifi.h"

#define VEL_PRUEBA_RPM      90.0f
#define ESPERA_ARRANQUE_MS  5000u
#define DISTANCIA_PRUEBA_MM 3000.0f

#define TICKS_CONTROL       (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_WIFI          (WIFI_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_TELEMETRIA    (TELEMETRIA_PERIODO_MS / PERIODO_BASE_MS)

typedef enum { FASE_ESPERA, FASE_ANDANDO, FASE_FIN } fase_t;

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_wifi = false;
static bool flag_telemetria = false;

static fase_t fase = FASE_ESPERA;
static uint32_t espera_ms = 0u;
static float distancia_mm = 0.0f;
static navegacion_estado_t pose;     /* x, y y rumbo solo con encoders */

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_wifi = 0u;
    static uint32_t n_tel = 0u;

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

/* Odometria con encoders: el rumbo cambia por la diferencia de avance de las ruedas. */
static void actualizar_pose(float ds_a, float ds_b) {
    const float ds = 0.5f * (ds_a + ds_b);
    const float yaw_antes = pose.yaw_deg * RAD_POR_GRADO;
    const float yaw_ahora = yaw_antes + (ds_b - ds_a) / ANCHO_MM;
    const float yaw_medio = 0.5f * (yaw_antes + yaw_ahora);
    pose.x_mm += ds * cosf(yaw_medio);
    pose.y_mm += ds * sinf(yaw_medio);
    pose.yaw_deg = yaw_ahora * GRADOS_POR_RAD;
    distancia_mm += ds;
}

static void paso_control(void) {
    traccion_estado_t tr;

    traccion_atender();
    traccion_obtener_estado(&tr);
    actualizar_pose(tr.ds_a, tr.ds_b);

    if (tr.atasco && fase == FASE_ANDANDO) {
        fase = FASE_FIN;
        pose.alerta = ALERTA_ATASCO;
        printf("Atasco: rueda bloqueada, motores detenidos\n");
    }
    switch (fase) {
        case FASE_ESPERA:
            espera_ms += CONTROL_PERIODO_MS;
            if (espera_ms >= ESPERA_ARRANQUE_MS) {
                pose.x_mm = pose.y_mm = pose.yaw_deg = 0.0f;
                distancia_mm = 0.0f;
                pose.modo = MODO_LIMPIEZA;
                fase = FASE_ANDANDO;
                printf("Arranca: %.0f RPM en las dos ruedas\n", VEL_PRUEBA_RPM);
            }
            break;
        case FASE_ANDANDO:
            if (distancia_mm >= DISTANCIA_PRUEBA_MM) {
                traccion_detener();
                pose.modo = MODO_REPOSO;
                fase = FASE_FIN;
                printf("Fin: %.0f mm recorridos\n", distancia_mm);
            } else {
                traccion_fijar_metas(VEL_PRUEBA_RPM, VEL_PRUEBA_RPM);
            }
            break;
        case FASE_FIN:
            traccion_detener();
            pose.modo = (pose.alerta == ALERTA_NINGUNA) ? MODO_REPOSO : MODO_SEGURIDAD;
            break;
    }
    wifi_actualizar_estado(&pose);
}

static void imprimir_telemetria(void) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    printf("%lu,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f\n",
           (unsigned long)(ticks_5ms * PERIODO_BASE_MS), pose.x_mm, pose.y_mm, pose.yaw_deg,
           tr.rpm_a, tr.rpm_b, tr.pwm_a, tr.pwm_b);
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    pose.modo = MODO_REPOSO;
    pose.alerta = ALERTA_NINGUNA;

    (void)wifi_iniciar();
    printf("Prueba recta: %.0f RPM fijas, solo encoders, arranca en %u s, %.0f mm\n",
           VEL_PRUEBA_RPM, ESPERA_ARRANQUE_MS / 1000u, DISTANCIA_PRUEBA_MM);
    printf("t_ms,x_mm,y_mm,rumbo_deg,rpm_a,rpm_b,pwm_a,pwm_b\n");

    traccion_habilitar(true);
    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_control && !flag_wifi && !flag_telemetria) {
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
