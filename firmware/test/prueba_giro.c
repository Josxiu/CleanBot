/* Prueba en placa: giro en el sitio controlado solo por encoders; la IMU se lee para comparar. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "imu.h"
#include "systick.h"
#include "traccion.h"

static const float giros[] = { 90.0f, -90.0f };   /* + izquierda, - derecha */
#define N_GIROS         (sizeof(giros) / sizeof(giros[0]))
#define PAUSA_MS        3000u       /* quieto entre giros */
#define VEL_RPM         25.0f       /* lento para frenar cerca del angulo pedido */
#define ESPERA_MS       6000u       /* tiempo para soltar el robot (y calibrar la IMU) */
#define FRENADO_MS      1500u       /* sigue midiendo tras frenar */
#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (100u / PERIODO_BASE_MS)

typedef enum {
    FASE_ESPERA = 0,
    FASE_GIRO,
    FASE_FRENADO,
    FASE_FIN
} fase_t;

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;
static fase_t fase = FASE_ESPERA;
static uint32_t inicio_fase_ms = 0u;
static float giro_enc_deg = 0.0f;   /* giro por diferencia de encoders */
static float giro_imu_deg = 0.0f;   /* giro medido por el giroscopio (solo para comparar) */
static float giro_al_frenar = 0.0f;
static uint32_t i_giro = 0u;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static uint32_t ahora_ms(void) {
    return ticks_5ms * PERIODO_BASE_MS;
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_rep = 0u;

    imu_pedir_lectura();
    if (++n_ctrl >= TICKS_CONTROL) {
        n_ctrl = 0u;
        flag_control = true;
    }
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static void cambiar_fase(fase_t f) {
    fase = f;
    inicio_fase_ms = ahora_ms();
}

static void paso_control(void) {
    traccion_estado_t tr;
    traccion_atender();
    traccion_obtener_estado(&tr);
    giro_enc_deg += (tr.ds_b - tr.ds_a) / ANCHO_MM * GRADOS_POR_RAD;
    giro_imu_deg += imu_tomar_delta_yaw(NULL);
    const float meta = giros[(i_giro < N_GIROS) ? i_giro : 0u];
    const float dir = (meta > 0.0f) ? 1.0f : -1.0f;

    switch (fase) {
        case FASE_ESPERA:
            if (ahora_ms() - inicio_fase_ms >= ((i_giro == 0u) ? ESPERA_MS : PAUSA_MS)) {
                giro_enc_deg = 0.0f;
                giro_imu_deg = 0.0f;
                traccion_fijar_metas(-dir * VEL_RPM, dir * VEL_RPM);
                printf("Gira %.0f grados a la %s (ANCHO_MM %.0f, %.0f RPM)\n", meta,
                       (meta > 0.0f) ? "izquierda" : "derecha", ANCHO_MM, VEL_RPM);
                cambiar_fase(FASE_GIRO);
            }
            break;

        case FASE_GIRO:
            if (tr.atasco) {
                traccion_detener();
                printf("Atasco: frena\n");
                cambiar_fase(FASE_FRENADO);
            } else if (dir * giro_enc_deg >= dir * meta) {
                traccion_detener();
                giro_al_frenar = giro_enc_deg;
                gpio_put(GP_BUZZER, 1);
                cambiar_fase(FASE_FRENADO);
            }
            break;

        case FASE_FRENADO:
            if (ahora_ms() - inicio_fase_ms >= FRENADO_MS) {
                gpio_put(GP_BUZZER, 0);
                printf("RESULTADO: encoders %.1f grados (al frenar %.1f), IMU %.1f grados."
                       " Mira cuanto giro de verdad.\n", giro_enc_deg, giro_al_frenar, giro_imu_deg);
                i_giro++;
                cambiar_fase((i_giro < N_GIROS) ? FASE_ESPERA : FASE_FIN);
            }
            break;

        case FASE_FIN:
            break;
    }
}

static void imprimir_reporte(void) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    if (fase == FASE_ESPERA) {
        if ((ahora_ms() - inicio_fase_ms) % 1000u < 100u) {
            printf("Arranca en %lu s (IMU %s)\n",
                   (unsigned long)((((i_giro == 0u) ? ESPERA_MS : PAUSA_MS) - (ahora_ms() - inicio_fase_ms) + 999u) / 1000u),
                   imu_calibrada() ? "calibrada" : "calibrando");
        }
    } else if (fase != FASE_FIN) {
        printf("t=%5.2fs | encoders=%6.1f | IMU=%6.1f | rpm=(%5.1f,%5.1f)\n",
               (float)ahora_ms() / 1000.0f, giro_enc_deg, giro_imu_deg, tr.rpm_a, tr.rpm_b);
    }
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    gpio_init(GP_BUZZER);
    gpio_set_dir(GP_BUZZER, GPIO_OUT);
    gpio_put(GP_BUZZER, 0);
    sleep_ms(500);
    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X).\n", MPU_WHO_AM_I);
        sleep_ms(1000);
    }
    traccion_habilitar(true);

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
    cambiar_fase(FASE_ESPERA);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_imu_lista && !flag_control && !flag_reporte) {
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
