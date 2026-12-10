/** @file main.c
 * @brief Programa principal del CleanBot: Polling + Interrupciones estricto con __wfi().
 */
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"

#include "borde.h"
#include "buzzer.h"
#include "config.h"
#include "imu.h"
#include "microinterruptores.h"
#include "navegacion.h"
#include "succion.h"
#include "systick.h"
#include "tof.h"
#include "traccion.h"
#include "wifi.h"

#define TICKS_CONTROL       (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_WIFI          (WIFI_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_TELEMETRIA    (TELEMETRIA_PERIODO_MS / PERIODO_BASE_MS)

/** Unicas variables tocadas por isr_systick. */
static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;

/** Microinterruptores del parachoques (RF-03). */
static boton_t choque_izq;
static boton_t choque_der;

/** Banderas de tareas periodicas despachadas desde main. */
static bool flag_control = false;
static bool flag_wifi = false;
static bool flag_telemetria = false;

/** ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

/** Informa a navegacion el estado actual del ToF (lectura nueva o vencimiento). */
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
    static uint32_t n_wifi = 0u;
    static uint32_t n_tel = 0u;

    watchdog_update();          /* si el bucle se cuelga, reinicia la Pico */
    imu_pedir_lectura();
    borde_atender();            /* anticaida: filtro por conteo, 1 muestra por tick */
    navegacion_atender_borde(); /* reaccion inmediata al vacio */
    boton_atender(&choque_izq); /* parachoques: antirrebote por conteo */
    boton_atender(&choque_der);
    const bool toco_izq = boton_fue_presionado(&choque_izq);
    const bool toco_der = boton_fue_presionado(&choque_der);
    navegacion_atender_parachoques(toco_izq, toco_der);
    tof_vigilar();              /* vigencia 150 ms y respaldo por nivel sin bloquear */
    supervisar_tof();           /* avisa a navegacion si hubo vencimiento o FALLO */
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

/** Pasa al Wi-Fi las lecturas de los sensores para revisarlos desde el visor. */
static void informar_sensores(void) {
    imu_estado_t imu;
    imu_obtener_estado(&imu);
    const wifi_sensores_t s = {
        .borde = (uint8_t)borde_lado_actual(),
        .choque = (uint8_t)((boton_esta_presionado(&choque_izq) ? 1u : 0u)
                            | (boton_esta_presionado(&choque_der) ? 2u : 0u)),
        .inclinacion = fmaxf(fabsf(imu.roll), fabsf(imu.pitch)),
        .imu_fallos = imu.fallos,
        .imu_muestras = imu.muestras
    };
    wifi_actualizar_sensores(&s);
}

static void paso_control(void) {
    navegacion_estado_t est;
    traccion_atender();
    navegacion_atender();
    navegacion_obtener_estado(&est);
    succion_atender(navegacion_andando(est.modo));  /* apagada en reposo, seguridad y deposito lleno */
    buzzer_atender(&est);           /* pitidos de arranque y alarmas */
    wifi_actualizar_estado(&est);
    informar_sensores();
}

static void imprimir_telemetria(void) {
    navegacion_estado_t est;
    navegacion_obtener_estado(&est);
    imu_estado_t imu;
    imu_obtener_estado(&imu);
    const uint32_t t_ms = ticks_5ms * PERIODO_BASE_MS;

    printf("%lu,%.1f,%.1f,%.2f,%s,%s,%u,%s,%u,%u,%.1f,%lu\n",
           (unsigned long)t_ms, est.x_mm, est.y_mm, est.yaw_deg,
           navegacion_nombre_modo(est.modo),
           navegacion_nombre_alerta(est.alerta),
           (unsigned)est.distancia_mm, obstaculo_nombre(est.estado_tof),
           (unsigned)borde_lado_actual(), (unsigned)succion_encendida(),
           est.rumbo_meta_deg, (unsigned long)imu.muestras);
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
    if (watchdog_enable_caused_reboot()) {   /* solo cuelgues; no el reinicio al cargar el .uf2 */
        navegacion_inhibir_arranque();  /* queda quieto tras reinicio por watchdog */
    }
    succion_iniciar();
    buzzer_iniciar();
    /* Integracion futura: iniciar boton START/STOP y LED. */

    sleep_ms(500);
    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X).\n", MPU_WHO_AM_I);
        sleep_ms(1000);
    }

    (void)wifi_iniciar();
    wifi_registrar_orden(navegacion_ejecutar_orden);
    wifi_registrar_velocidad(navegacion_fijar_velocidad);

    /* Si el ToF no responde, el robot sigue sin el (zigzag por distancia fija). */
    const tof_config_t cfg_tof = { TOF_BUS_I2C, TOF_PIN_SDA, TOF_PIN_SCL, TOF_PIN_IRQ, TOF_BUS_HZ };
    if (tof_iniciar(&cfg_tof)) {
        navegacion_activar_tof();
        printf("ToF listo (I2C0, GP%u/GP%u)\n", (unsigned)TOF_PIN_SDA, (unsigned)TOF_PIN_SCL);
    } else {
        printf("AVISO: ToF no responde, sigue sin el\n");
    }
    printf("t_ms,x_mm,y_mm,yaw_deg,modo,alerta,tof_mm,tof,borde,succion,rumbo_meta,imu_muestras\n");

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
        && !flag_control && !flag_wifi && !flag_telemetria) {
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
        /* Integracion futura: if (flag_boton) */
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
