/* Diagnostico de parada: registra en RAM cada 50 ms y guarda en Flash cada corrida que para (4 ultimas). */
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"

#include "borde.h"
#include "buzzer.h"
#include "config.h"
#include "imu.h"
#include "microinterruptores.h"
#include "navegacion.h"
#include "obstaculo.h"
#include "succion.h"
#include "systick.h"
#include "tof.h"
#include "traccion.h"

#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_VOLCADO   (5000u / PERIODO_BASE_MS)
#define REG_RANURAS     4u          /* corridas guardadas: sectores -3 a -6 de la Flash */
#define REG_OFFSET(k)   (PICO_FLASH_SIZE_BYTES - (3u + (k)) * FLASH_SECTOR_SIZE)
#define REG_MAGICO      0x44494147u /* "DIAG" */
#define DIAG_USAR_TOF   0           /* 0: sin ToF, zigzag con carril de largo fijo */
#define ESPERA_ARRANQUE_MS  10000u  /* tras calibrar: tiempo para leer la Flash antes de andar */
#define RPM_MOVIO       10          /* alguna rueda paso de esto: hubo movimiento real */
#define GUARDAR_DOBLE_MS    2000u   /* los dos parachoques presionados tanto tiempo: para y guarda */

typedef struct {
    uint16_t t_50ms;
    uint8_t  modo;
    uint8_t  alerta;
    int16_t  rpm_a;
    int16_t  rpm_b;
    uint16_t tof_mm;
    uint8_t  estado_tof;
    uint8_t  borde_choque;
    uint16_t imu_muestras;
    uint16_t imu_fallos;
} diag_muestra_t;

typedef struct {
    uint32_t magico;
    uint32_t numero;                /* numero de corrida, crece en cada guardado */
    uint32_t n;
    uint8_t  modo_final;
    uint8_t  alerta_final;
    uint8_t  tof_inicio;
    uint8_t  pausada;
    uint8_t  a_pedido;              /* 1: guardado con los dos parachoques */
    uint8_t  reservado;
    uint16_t alertas_imu;           /* veces que salto "IMU sin datos" */
    uint16_t choques;
    uint16_t bordes;
    uint16_t reservado2;
    uint32_t imu_sin_datos_ms;      /* tiempo total con la alerta de IMU */
    uint32_t imu_hueco_max_ms;      /* tramo mas largo con la alerta de IMU */
    uint32_t imu_fallos;            /* lecturas fallidas de la IMU en la corrida */
    uint32_t duracion_ms;           /* desde que arranco hasta que paro */
} diag_cabecera_t;

#define REG_MAX ((FLASH_SECTOR_SIZE - sizeof(diag_cabecera_t)) / sizeof(diag_muestra_t))

/* Unicas variables tocadas por isr_systick. */
static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;

static boton_t choque_izq;
static boton_t choque_der;
static bool flag_control = false;
static bool flag_volcado = false;

static diag_muestra_t anillo[REG_MAX];
static uint32_t anillo_pos = 0u;
static uint32_t anillo_total = 0u;
static uint32_t paso_num = 0u;
static bool tof_ok_inicio = false;
static bool hubo_arranque = false;
static bool guardado = false;
static bool ruedas_movidas = false;
static uint32_t espera_ms = 0u;
static uint32_t doble_ms = 0u;
static uint16_t n_alertas_imu = 0u, n_choques = 0u, n_bordes = 0u;
static uint32_t imu_sin_ms = 0u, imu_hueco_ms = 0u, imu_hueco_max = 0u;
static uint32_t imu_fallos_inicio = 0u;
static alerta_t alerta_previa = ALERTA_NINGUNA;
static modo_t modo_previo = MODO_REPOSO;
static uint8_t sector[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void supervisar_tof(void) {
    tof_info_t t;
    tof_obtener_estado(&t);
    const navegacion_tof_t in = {
        .estado = t.estado,
        .valida = t.valida,
        .permiso = t.puede_avanzar,
        .mm = t.raw_mm,
        .muestras = t.muestras,
        .edad_ms = t.edad_valida_ms
    };
    navegacion_supervisar_tof(&in, time_us_64());
}

static void atender_tof(void) {
    tof_atender();
    supervisar_tof();
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_volc = 0u;

    watchdog_update();
    imu_pedir_lectura();
    borde_atender();
    navegacion_atender_borde();
    boton_atender(&choque_izq);
    boton_atender(&choque_der);
    navegacion_atender_parachoques(boton_fue_presionado(&choque_izq),
                                   boton_fue_presionado(&choque_der));
    tof_vigilar();
    supervisar_tof();
    if (++n_ctrl >= TICKS_CONTROL) {
        n_ctrl = 0u;
        flag_control = true;
    }
    if (++n_volc >= TICKS_VOLCADO) {
        n_volc = 0u;
        flag_volcado = true;
    }
}

static const diag_cabecera_t *cabecera(uint32_t k) {
    return (const diag_cabecera_t *)(XIP_BASE + REG_OFFSET(k));
}

static bool ranura_valida(uint32_t k) {
    const diag_cabecera_t *c = cabecera(k);
    return c->magico == REG_MAGICO && c->n <= REG_MAX;
}

static void volcar_ranura(uint32_t k) {
    const diag_cabecera_t *c = cabecera(k);
    const diag_muestra_t *m = (const diag_muestra_t *)(XIP_BASE + REG_OFFSET(k) + sizeof(diag_cabecera_t));
    printf("=== DIAG FLASH corrida %lu: n=%lu, modo_final=%s, alerta_final=%s, tof_inicio=%u, pausada=%u ===\n",
           (unsigned long)c->numero, (unsigned long)c->n,
           navegacion_nombre_modo((modo_t)c->modo_final),
           navegacion_nombre_alerta((alerta_t)c->alerta_final),
           (unsigned)c->tof_inicio, (unsigned)c->pausada);
    printf("RESUMEN: duracion=%lu s, a_pedido=%u, alertas_imu=%u, imu_sin_datos=%lu ms (hueco max %lu ms), "
           "imu_fallos=%lu, choques=%u, bordes=%u\n",
           (unsigned long)(c->duracion_ms / 1000u), (unsigned)c->a_pedido, (unsigned)c->alertas_imu,
           (unsigned long)c->imu_sin_datos_ms, (unsigned long)c->imu_hueco_max_ms,
           (unsigned long)c->imu_fallos, (unsigned)c->choques, (unsigned)c->bordes);
    printf("t_ms,modo,alerta,rpm_a,rpm_b,tof_mm,tof,imu_muestras,imu_fallos,borde,choque\n");
    for (uint32_t i = 0u; i < c->n; i++) {
        watchdog_update();
        const unsigned borde = (unsigned)(m[i].borde_choque & 0x03u);
        const unsigned choque = (unsigned)((m[i].borde_choque >> 2) & 0x03u);
        printf("%lu,%s,%s,%d,%d,%u,%s,%u,%u,%u,%u\n",
               (unsigned long)m[i].t_50ms * CONTROL_PERIODO_MS,
               navegacion_nombre_modo((modo_t)m[i].modo),
               navegacion_nombre_alerta((alerta_t)m[i].alerta),
               (int)m[i].rpm_a, (int)m[i].rpm_b,
               (unsigned)m[i].tof_mm, obstaculo_nombre((tof_estado_t)m[i].estado_tof),
               (unsigned)m[i].imu_muestras, (unsigned)m[i].imu_fallos,
               borde, choque);
    }
    printf("=== FIN corrida %lu ===\n", (unsigned long)c->numero);
}

/* Vuelca las corridas guardadas de la mas vieja a la mas nueva. */
static void volcar_flash(void) {
    uint32_t vistas = 0u;
    uint32_t ultimo = 0u;
    while (vistas < REG_RANURAS) {
        uint32_t k_min = REG_RANURAS;
        for (uint32_t k = 0u; k < REG_RANURAS; k++) {
            if (ranura_valida(k) && cabecera(k)->numero > ultimo
                && (k_min == REG_RANURAS || cabecera(k)->numero < cabecera(k_min)->numero)) {
                k_min = k;
            }
        }
        if (k_min == REG_RANURAS) {
            break;
        }
        volcar_ranura(k_min);
        ultimo = cabecera(k_min)->numero;
        vistas++;
    }
    if (vistas == 0u) {
        printf("DIAG: sin corridas guardadas en Flash\n");
    }
}

static void guardar_flash(const navegacion_estado_t *est, bool a_pedido) {
    memset(sector, 0xFF, sizeof(sector));
    diag_cabecera_t *cab = (diag_cabecera_t *)sector;
    diag_muestra_t *dst = (diag_muestra_t *)(sector + sizeof(diag_cabecera_t));
    const uint32_t n = (anillo_total < REG_MAX) ? anillo_total : REG_MAX;
    const uint32_t inicio = (anillo_total < REG_MAX) ? 0u : anillo_pos;

    /* Ranura libre o la de la corrida mas vieja; el numero sigue al mayor guardado. */
    uint32_t ranura = 0u;
    uint32_t mayor = 0u;
    bool hay_libre = false;
    for (uint32_t k = 0u; k < REG_RANURAS; k++) {
        if (!ranura_valida(k)) {
            if (!hay_libre) {
                ranura = k;
                hay_libre = true;
            }
            continue;
        }
        if (cabecera(k)->numero > mayor) {
            mayor = cabecera(k)->numero;
        }
        if (!hay_libre && cabecera(k)->numero < cabecera(ranura)->numero) {
            ranura = k;
        }
    }
    if (!hay_libre) {
        for (uint32_t k = 0u; k < REG_RANURAS; k++) {
            if (cabecera(k)->numero < cabecera(ranura)->numero) {
                ranura = k;
            }
        }
    }

    cab->magico = REG_MAGICO;
    cab->numero = mayor + 1u;
    cab->n = n;
    cab->modo_final = (uint8_t)est->modo;
    cab->alerta_final = (uint8_t)est->alerta;
    cab->tof_inicio = tof_ok_inicio ? 1u : 0u;
    cab->pausada = est->pausada ? 1u : 0u;
    imu_estado_t imu;
    imu_obtener_estado(&imu);
    cab->a_pedido = a_pedido ? 1u : 0u;
    cab->alertas_imu = n_alertas_imu;
    cab->choques = n_choques;
    cab->bordes = n_bordes;
    cab->imu_sin_datos_ms = imu_sin_ms;
    cab->imu_hueco_max_ms = imu_hueco_max;
    cab->imu_fallos = imu.fallos - imu_fallos_inicio;
    cab->duracion_ms = paso_num * CONTROL_PERIODO_MS;

    for (uint32_t i = 0u; i < n; i++) {
        dst[i] = anillo[(inicio + i) % REG_MAX];
    }

    watchdog_update();
    const uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(REG_OFFSET(ranura), FLASH_SECTOR_SIZE);
    flash_range_program(REG_OFFSET(ranura), sector, FLASH_SECTOR_SIZE);
    restore_interrupts(irq);
    watchdog_update();
    printf("DIAG: corrida %lu guardada en Flash (%lu muestras, alerta=%s)\n",
           (unsigned long)cab->numero, (unsigned long)n, navegacion_nombre_alerta(est->alerta));
}

static void registrar_muestra(const navegacion_estado_t *est) {
    traccion_estado_t tr;
    imu_estado_t imu;
    traccion_obtener_estado(&tr);
    imu_obtener_estado(&imu);

    const uint8_t b = (uint8_t)borde_lado_actual() & 0x03u;
    const uint8_t ch = (uint8_t)((boton_esta_presionado(&choque_izq) ? 1u : 0u)
                                 | (boton_esta_presionado(&choque_der) ? 2u : 0u));
    anillo[anillo_pos] = (diag_muestra_t){
        .t_50ms = (uint16_t)paso_num,
        .modo = (uint8_t)est->modo,
        .alerta = (uint8_t)est->alerta,
        .rpm_a = (int16_t)tr.rpm_a,
        .rpm_b = (int16_t)tr.rpm_b,
        .tof_mm = est->distancia_mm,
        .estado_tof = (uint8_t)est->estado_tof,
        .borde_choque = (uint8_t)(b | (ch << 2)),
        .imu_muestras = (uint16_t)(imu.muestras & 0xFFFFu),
        .imu_fallos = (uint16_t)(imu.fallos & 0xFFFFu)
    };
    /* Conteo de eventos de toda la corrida. */
    if (est->alerta == ALERTA_IMU) {
        if (alerta_previa != ALERTA_IMU) {
            n_alertas_imu++;
            imu_hueco_ms = 0u;
        }
        imu_sin_ms += CONTROL_PERIODO_MS;
        imu_hueco_ms += CONTROL_PERIODO_MS;
        if (imu_hueco_ms > imu_hueco_max) {
            imu_hueco_max = imu_hueco_ms;
        }
    }
    if (est->modo == MODO_CHOQUE && modo_previo != MODO_CHOQUE) {
        n_choques++;
    }
    if (est->modo == MODO_BORDE && modo_previo != MODO_BORDE) {
        n_bordes++;
    }
    alerta_previa = est->alerta;
    modo_previo = est->modo;
    if (abs((int)tr.rpm_a) >= RPM_MOVIO || abs((int)tr.rpm_b) >= RPM_MOVIO) {
        ruedas_movidas = true;
    }
    anillo_pos = (anillo_pos + 1u) % REG_MAX;
    anillo_total++;
    paso_num++;
}

static void paso_control(void) {
    navegacion_estado_t est;
    traccion_atender();
    navegacion_atender();
    navegacion_obtener_estado(&est);
    succion_atender(navegacion_andando(est.modo));
    buzzer_atender(&est);

    /* Arranque propio tras la espera, para alcanzar a leer la Flash por USB. */
    if (!hubo_arranque && est.modo == MODO_REPOSO && !watchdog_enable_caused_reboot()) {
        espera_ms += CONTROL_PERIODO_MS;
        if (espera_ms >= ESPERA_ARRANQUE_MS) {
            navegacion_iniciar_zigzag();
        }
    }
    if (navegacion_andando(est.modo) && !hubo_arranque) {
        hubo_arranque = true;
        imu_estado_t imu;
        imu_obtener_estado(&imu);
        imu_fallos_inicio = imu.fallos;
    }
    if (hubo_arranque && !guardado) {
        registrar_muestra(&est);
        /* Los dos parachoques sostenidos: para y guarda aunque no haya fallado nada. */
        if (boton_esta_presionado(&choque_izq) && boton_esta_presionado(&choque_der)) {
            doble_ms += CONTROL_PERIODO_MS;
        } else {
            doble_ms = 0u;
        }
        if (doble_ms >= GUARDAR_DOBLE_MS) {
            navegacion_detener();
            navegacion_obtener_estado(&est);
            guardar_flash(&est, true);
            guardado = true;
        } else if (!navegacion_andando(est.modo)) {    /* paro: reposo, pausa, seguridad o deposito */
            if (ruedas_movidas) {
                guardar_flash(&est, false);
            } else {
                printf("DIAG: paro sin mover las ruedas (bateria de motores?), no se guarda\n");
            }
            guardado = true;
        }
    }
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    navegacion_iniciar();
    borde_iniciar();
    boton_iniciar(&choque_izq, GP_PARACHOQUES_IZQ, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    boton_iniciar(&choque_der, GP_PARACHOQUES_DER, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    navegacion_inhibir_arranque();          /* arranca paso_control tras ESPERA_ARRANQUE_MS */
    succion_iniciar();
    buzzer_iniciar();

    sleep_ms(500);
    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X).\n", MPU_WHO_AM_I);
        sleep_ms(1000);
    }

#if DIAG_USAR_TOF
    const tof_config_t cfg_tof = { TOF_BUS_I2C, TOF_PIN_SDA, TOF_PIN_SCL, TOF_PIN_IRQ, TOF_BUS_HZ };
    if (tof_iniciar(&cfg_tof)) {
        navegacion_activar_tof();
        tof_ok_inicio = true;
        printf("ToF listo (I2C0, GP%u/GP%u)\n", (unsigned)TOF_PIN_SDA, (unsigned)TOF_PIN_SCL);
    } else {
        printf("AVISO: ToF no responde, sigue sin el\n");
    }
#else
    printf("ToF desactivado: zigzag con carril fijo de %.0f mm\n", (double)CARRIL_LARGO_MM);
#endif

    traccion_habilitar(true);
    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
    watchdog_enable(WATCHDOG_MS, true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_imu_lista && !flag_tof_dato && !flag_tof_i2c
        && !flag_control && !flag_volcado) {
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
        if (flag_tof_dato || flag_tof_i2c) {
            atender_tof();
        }
        if (flag_control) {
            flag_control = false;
            paso_control();
        }
        if (flag_volcado) {
            flag_volcado = false;
            if (!hubo_arranque || guardado) {
                volcar_flash();
            }
        }
        dormir();
    }
}
