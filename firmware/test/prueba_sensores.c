/* Prueba en placa de todos los sensores con el robot quieto: motores deshabilitados (STBY en bajo). */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "borde.h"
#include "config.h"
#include "imu.h"
#include "microinterruptores.h"
#include "systick.h"
#include "tof.h"
#include "traccion.h"

#define TICKS_CONTROL   (CONTROL_PERIODO_MS / PERIODO_BASE_MS)
#define TICKS_REPORTE   (500u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_control = false;
static bool flag_reporte = false;
static bool tof_ok = false;
static boton_t choque_izq;
static boton_t choque_der;
static float dist_a_mm = 0.0f;  /* avance acumulado de cada rueda (empujando el robot a mano) */
static float dist_b_mm = 0.0f;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_ctrl = 0u;
    static uint32_t n_rep = 0u;

    imu_pedir_lectura();
    borde_atender();
    boton_atender(&choque_izq);
    boton_atender(&choque_der);
    if (tof_ok) {
        tof_vigilar();
    }
    if (++n_ctrl >= TICKS_CONTROL) {
        n_ctrl = 0u;
        flag_control = true;
    }
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

/* Lee los encoders; con metas en 0 y STBY en bajo los motores no se mueven. */
static void paso_control(void) {
    traccion_estado_t tr;
    traccion_atender();
    traccion_obtener_estado(&tr);
    dist_a_mm += tr.ds_a;
    dist_b_mm += tr.ds_b;
}

static void imprimir_reporte(void) {
    imu_estado_t imu;
    borde_estado_t bd;
    tof_info_t tof = { 0 };
    imu_obtener_estado(&imu);
    borde_obtener_estado(&bd);
    if (tof_ok) {
        tof_obtener_estado(&tof);
    }
    printf("t=%5.1fs | IMU %s roll=%5.1f pitch=%5.1f gz=%6.2f muestras=%lu fallos=%lu"
           " | ToF %4u mm %-11s | borde I=%s D=%s | choque I=%u D=%u | enc A=%6.1f B=%6.1f mm\n",
           (float)(ticks_5ms * PERIODO_BASE_MS) / 1000.0f,
           imu.calibrada ? "ok " : "cal", imu.roll, imu.pitch, imu.gz,
           (unsigned long)imu.muestras, (unsigned long)imu.fallos,
           (unsigned)tof.raw_mm, tof_ok ? obstaculo_nombre(tof.estado) : "SIN_TOF",
           bd.vacio_izq ? "VACIO" : "piso", bd.vacio_der ? "VACIO" : "piso",
           (unsigned)boton_esta_presionado(&choque_izq), (unsigned)boton_esta_presionado(&choque_der),
           dist_a_mm, dist_b_mm);
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    traccion_habilitar(false);      /* motores apagados: solo se leen los encoders */
    borde_iniciar();
    boton_iniciar(&choque_izq, GP_PARACHOQUES_IZQ, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    boton_iniciar(&choque_der, GP_PARACHOQUES_DER, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    sleep_ms(1500);

    printf("Prueba de sensores (motores apagados). Empuja el robot a mano para ver los encoders.\n");
    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X).\n", MPU_WHO_AM_I);
        sleep_ms(1000);
    }
    const tof_config_t cfg_tof = { TOF_BUS_I2C, TOF_PIN_SDA, TOF_PIN_SCL, TOF_PIN_IRQ, TOF_BUS_HZ };
    tof_ok = tof_iniciar(&cfg_tof);
    printf(tof_ok ? "ToF listo\n" : "AVISO: ToF no responde\n");

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_imu_lista && !flag_tof_dato && !flag_tof_i2c
        && !flag_control && !flag_reporte) {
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
        if (tof_ok && (flag_tof_dato || flag_tof_i2c)) {
            tof_atender();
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
