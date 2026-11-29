/* Prueba en placa de la IMU MPU-6500: I2C por IRQ, calibracion y vuelco > 45 grados. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "imu.h"
#include "systick.h"

#define TICKS_REPORTE   (1000u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_reporte = false;
static uint32_t muestras_ant = 0u;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_rep = 0u;
    imu_pedir_lectura();
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static void imprimir_reporte(void) {
    imu_estado_t e;
    imu_obtener_estado(&e);
    const uint32_t tasa = e.muestras - muestras_ant;
    muestras_ant = e.muestras;

    const char *estado_txt = !e.calibrada ? "CALIB" : (e.vuelco ? "VUELCO" : "OK");
    printf("rate=%3lu Hz | fallos=%lu | %-6s | roll=%6.2f pitch=%6.2f gz=%6.2f | a=(%.2f,%.2f,%.2f)\n",
           (unsigned long)tasa, (unsigned long)e.fallos, estado_txt,
           e.roll, e.pitch, e.gz, e.ax, e.ay, e.az);
}

static void iniciar(void) {
    stdio_init_all();
    sleep_ms(2000);
    printf("Prueba IMU MPU-6500 (i2c1 SDA=GP%u SCL=GP%u, 100 kHz, 0x%02X)\n",
           PIN_I2C_SDA, PIN_I2C_SCL, MPU_DIR);

    while (!imu_iniciar()) {
        printf("ERROR: MPU-6500 no responde (WHO_AM_I esperado 0x%02X). Reintentando...\n",
               MPU_WHO_AM_I);
        sleep_ms(1000);
    }
    printf("IMU iniciada. Mantener quieta ~2.5 s para calibrar...\n");

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_imu_lista && !flag_reporte) {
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
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
