/* Prueba en placa (mesa o piso): avanza 1 m recto contando solo los encoders y guarda en flash lo que vio la IMU. */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#include "borde.h"
#include "config.h"
#include "imu.h"
#include "microinterruptores.h"
#include "systick.h"
#include "traccion.h"

#define DISTANCIA_MM    1000.0f     /* largo de la regla */
#define VEL_RPM         40.0f       /* lento para que frene casi en el sitio */
#define ESPERA_MS       6000u       /* tiempo para soltar el robot (y calibrar la IMU) */
#define FRENADO_MS      1000u       /* sigue midiendo tras frenar: cuenta lo que se desliza */
#define MIN_GUARDAR_MM  100.0f      /* un intento que no avanzo no borra el registro anterior */
#define REPETIR_MS      10000u      /* al terminar, imprime el registro cada 10 s */
#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (250u / PERIODO_BASE_MS)

/* Registro en el ultimo sector de la flash (4 KB): sobrevive a quitar la alimentacion. */
#define REG_OFFSET      (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define REG_MAGICO      0x4D45545Au
#define REG_MAX         ((FLASH_SECTOR_SIZE - sizeof(cabecera_t)) / sizeof(muestra_t))

typedef struct {
    uint16_t t_50ms;        /* tiempo desde el arranque del avance, en pasos de 50 ms */
    int16_t  dist_mm;       /* avance promedio por encoders */
    int16_t  yaw_ddeg;      /* giro acumulado del giroscopio en decimas de grado */
    uint16_t fallos;        /* lecturas fallidas de la IMU desde el arranque del avance */
    int8_t   rpm_a, rpm_b;
    int8_t   pwm_a, pwm_b;
} muestra_t;

typedef struct {
    uint32_t magico;
    uint32_t n;
    float    dist_final_mm;
    uint32_t muestras_imu;  /* lecturas buenas de la IMU durante el avance */
} cabecera_t;

typedef enum {
    FASE_ESPERA = 0,
    FASE_AVANCE,
    FASE_FRENADO,
    FASE_FIN
} fase_t;

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;
static boton_t choque_izq;
static boton_t choque_der;
static fase_t fase = FASE_ESPERA;
static uint32_t inicio_fase_ms = 0u;
static uint32_t ultimo_volcado_ms = 0u;
static float dist_a_mm = 0.0f;
static float dist_b_mm = 0.0f;
static float dist_al_frenar_mm = 0.0f;
static float yaw_deg = 0.0f;
static uint32_t fallos_inicio = 0u;
static uint32_t muestras_inicio = 0u;
static uint32_t n_paso = 0u;

/* Buffer en RAM alineado al sector: cabecera + muestras, se escribe a la flash al final. */
static uint8_t sector[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));
static cabecera_t *const cab = (cabecera_t *)sector;
static muestra_t *const reg = (muestra_t *)(sector + sizeof(cabecera_t));

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static uint32_t ahora_ms(void) {
    return ticks_5ms * PERIODO_BASE_MS;
}

static int8_t a_int8(float v) {
    return (int8_t)(v > 127.0f ? 127 : (v < -127.0f ? -127 : (int)v));
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_rep = 0u;

    imu_pedir_lectura();
    borde_atender();            /* en la mesa: frena si un sensor ve el borde */
    boton_atender(&choque_izq);
    boton_atender(&choque_der);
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

/* Imprime el registro guardado en la flash (de esta prueba o de una anterior). */
static void volcar_registro(void) {
    const cabecera_t *c = (const cabecera_t *)(XIP_BASE + REG_OFFSET);
    const muestra_t *m = (const muestra_t *)(XIP_BASE + REG_OFFSET + sizeof(cabecera_t));
    if (c->magico != REG_MAGICO || c->n > REG_MAX) {
        printf("No hay registro guardado en la flash\n");
        return;
    }
    printf("=== REGISTRO GUARDADO: %lu muestras, avance final %.1f mm, IMU %lu lecturas buenas ===\n",
           (unsigned long)c->n, c->dist_final_mm, (unsigned long)c->muestras_imu);
    printf("t_s,dist_mm,yaw_deg,imu_fallos,rpm_a,rpm_b,pwm_a,pwm_b\n");
    for (uint32_t i = 0u; i < c->n; i++) {
        printf("%.2f,%d,%.1f,%u,%d,%d,%d,%d\n", m[i].t_50ms * 0.05f, m[i].dist_mm, m[i].yaw_ddeg / 10.0f,
               m[i].fallos, m[i].rpm_a, m[i].rpm_b, m[i].pwm_a, m[i].pwm_b);
    }
    printf("=== FIN DEL REGISTRO ===\n");
}

/* Escribe el buffer en la flash (solo al final de la prueba, con el robot quieto). */
static void guardar_registro(float dist_final) {
    imu_estado_t imu;
    imu_obtener_estado(&imu);
    cab->magico = REG_MAGICO;
    cab->dist_final_mm = dist_final;
    cab->muestras_imu = imu.muestras - muestras_inicio;
    const uint32_t estado = save_and_disable_interrupts();
    flash_range_erase(REG_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(REG_OFFSET, sector, FLASH_SECTOR_SIZE);
    restore_interrupts(estado);
    printf("Registro guardado en la flash (%lu muestras)\n", (unsigned long)cab->n);
}

static void anotar_muestra(const traccion_estado_t *tr, float dist) {
    imu_estado_t imu;
    imu_obtener_estado(&imu);
    if (cab->n >= REG_MAX) {
        return;
    }
    muestra_t *m = &reg[cab->n++];
    m->t_50ms = (uint16_t)n_paso;
    m->dist_mm = (int16_t)dist;
    m->yaw_ddeg = (int16_t)(yaw_deg * 10.0f);
    m->fallos = (uint16_t)(imu.fallos - fallos_inicio);
    m->rpm_a = a_int8(tr->rpm_a);
    m->rpm_b = a_int8(tr->rpm_b);
    m->pwm_a = a_int8(tr->pwm_a);
    m->pwm_b = a_int8(tr->pwm_b);
}

static void frenar(const char *motivo) {
    traccion_detener();
    dist_al_frenar_mm = 0.5f * (dist_a_mm + dist_b_mm);
    gpio_put(GP_BUZZER, 1);         /* pitido mientras frena */
    printf("Frena (%s) con %.1f mm\n", motivo, dist_al_frenar_mm);
    cambiar_fase(FASE_FRENADO);
}

static void paso_control(void) {
    traccion_estado_t tr;
    traccion_atender();
    traccion_obtener_estado(&tr);
    dist_a_mm += tr.ds_a;
    dist_b_mm += tr.ds_b;
    yaw_deg += imu_tomar_delta_yaw(NULL);   /* ya trae el signo IMU_YAW_SENTIDO */
    const float dist = 0.5f * (dist_a_mm + dist_b_mm);
    const bool choque = boton_esta_presionado(&choque_izq) || boton_esta_presionado(&choque_der);

    switch (fase) {
        case FASE_ESPERA:
            if (ahora_ms() - inicio_fase_ms >= ESPERA_MS) {
                imu_estado_t imu;
                imu_obtener_estado(&imu);
                dist_a_mm = 0.0f;
                dist_b_mm = 0.0f;
                yaw_deg = 0.0f;
                fallos_inicio = imu.fallos;
                muestras_inicio = imu.muestras;
                n_paso = 0u;
                memset(sector, 0xFF, sizeof(sector));
                cab->n = 0u;
                traccion_fijar_metas(VEL_RPM, VEL_RPM);
                printf("Arranca: %.0f mm a %.0f RPM (IMU %s)\n", DISTANCIA_MM, VEL_RPM,
                       imu.calibrada ? "calibrada" : "SIN CALIBRAR");
                cambiar_fase(FASE_AVANCE);
            }
            break;

        case FASE_AVANCE:
            n_paso++;
            anotar_muestra(&tr, dist);
            if (borde_lado_actual() != BORDE_NINGUNO) {
                frenar("borde de la mesa");
            } else if (tr.atasco) {
                frenar("atasco");
            } else if (choque) {
                frenar("parachoques");
            } else if (dist >= DISTANCIA_MM) {
                frenar("llego");
            }
            break;

        case FASE_FRENADO:
            n_paso++;
            anotar_muestra(&tr, dist);
            if (ahora_ms() - inicio_fase_ms >= FRENADO_MS) {
                gpio_put(GP_BUZZER, 0);
                printf("RESULTADO: encoders A=%.1f mm B=%.1f mm promedio=%.1f mm"
                       " (frenado anadio %.1f mm), giro IMU %.1f grados.\n",
                       dist_a_mm, dist_b_mm, dist, dist - dist_al_frenar_mm, yaw_deg);
                printf("Diametro corregido = %.1f x (real_mm / %.1f)\n", RUEDA_DIAMETRO_MM, dist);
                if (dist >= MIN_GUARDAR_MM) {
                    guardar_registro(dist);
                } else {
                    printf("No avanzo: se conserva el registro anterior\n");
                }
                volcar_registro();
                ultimo_volcado_ms = ahora_ms();
                cambiar_fase(FASE_FIN);
            }
            break;

        case FASE_FIN:
            if (ahora_ms() - ultimo_volcado_ms >= REPETIR_MS) {
                ultimo_volcado_ms = ahora_ms();
                volcar_registro();
            }
            break;
    }
}

static void imprimir_reporte(void) {
    traccion_estado_t tr;
    imu_estado_t imu;
    traccion_obtener_estado(&tr);
    imu_obtener_estado(&imu);
    if (fase == FASE_ESPERA) {
        printf("Arranca en %lu s (IMU %s)\n",
               (unsigned long)((ESPERA_MS - (ahora_ms() - inicio_fase_ms) + 999u) / 1000u),
               imu.calibrada ? "calibrada" : "calibrando");
    } else if (fase != FASE_FIN) {
        printf("t=%5.2fs | A=%6.1f mm B=%6.1f mm | rpm=(%5.1f,%5.1f) | yaw IMU=%6.1f | fallos IMU=%lu\n",
               (float)ahora_ms() / 1000.0f, dist_a_mm, dist_b_mm, tr.rpm_a, tr.rpm_b, yaw_deg,
               (unsigned long)(imu.fallos - fallos_inicio));
    }
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    borde_iniciar();
    boton_iniciar(&choque_izq, GP_PARACHOQUES_IZQ, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    boton_iniciar(&choque_der, GP_PARACHOQUES_DER, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    gpio_init(GP_BUZZER);
    gpio_set_dir(GP_BUZZER, GPIO_OUT);
    gpio_put(GP_BUZZER, 0);
    sleep_ms(500);

    printf("Prueba de 1 m con encoders (diametro %.1f mm, %.0f pulsos/vuelta)\n",
           RUEDA_DIAMETRO_MM, PULSOS_POR_VUELTA);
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
