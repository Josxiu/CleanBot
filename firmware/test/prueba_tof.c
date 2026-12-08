/* Prueba en placa del ToF VL53L0X: I2C0 por IRQ, sin motores ni IMU. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "systick.h"
#include "tof.h"

#define TICKS_REPORTE   (200u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_reporte = false;
static tof_estado_t estado_previo = TOF_SIN_DATOS;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void revisar_cambio_estado(void) {
    tof_info_t e;
    tof_obtener_estado(&e);
    if (e.estado != estado_previo) {
        estado_previo = e.estado;
        flag_reporte = true;
    }
}

static void atender_tick(void) {
    static uint32_t n_rep = 0u;

    tof_vigilar();
    revisar_cambio_estado();
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static void imprimir_reporte(void) {
    tof_info_t e;
    tof_obtener_estado(&e);
    printf("t=%7lu ms | tof=%-9s mm=%4u bruto=%2u valida=%u permiso=%u | irq=%lu muestras=%lu invalidas=%lu | %s\n",
           (unsigned long)(ticks_5ms * PERIODO_BASE_MS), obstaculo_nombre(e.estado),
           (unsigned)e.raw_mm, (unsigned)e.estado_bruto, (unsigned)e.valida, (unsigned)e.puede_avanzar,
           (unsigned long)e.irq, (unsigned long)e.muestras, (unsigned long)e.invalidas,
           e.motivo ? e.motivo : "inicio");
}

static void iniciar(void) {
    stdio_init_all();
    sleep_ms(2000);

    const tof_config_t cfg = { TOF_BUS_I2C, TOF_PIN_SDA, TOF_PIN_SCL, TOF_PIN_IRQ, TOF_BUS_HZ };
    printf("Prueba ToF: SDA=GP%u SCL=GP%u GPIO1=GP%u -> %s\n",
           (unsigned)TOF_PIN_SDA, (unsigned)TOF_PIN_SCL, (unsigned)TOF_PIN_IRQ,
           tof_iniciar(&cfg) ? "INIT OK" : "INIT ERROR");
    printf("Mano a menos de 10 cm: OBSTACULO. Sin nada al frente: LIBRE/SIN_RETORNO con mm=8190.\n");

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_tof_dato && !flag_tof_i2c && !flag_reporte) {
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
        if (flag_tof_dato || flag_tof_i2c) {
            tof_atender();
            revisar_cambio_estado();
        }
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
