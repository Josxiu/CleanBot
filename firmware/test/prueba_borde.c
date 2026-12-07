/* Prueba en placa de los sensores anticaida (2 x MH Sensor Series): lectura cruda, filtro y eventos. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "borde.h"
#include "config.h"
#include "systick.h"

#define TICKS_REPORTE   (250u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_reporte = false;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_rep = 0u;
    static borde_lado_t previo = BORDE_NINGUNO;

    borde_atender();

    /* Avisa de inmediato cuando cambia el estado filtrado (sirve para ajustar el potenciometro). */
    const borde_lado_t ahora = borde_lado_actual();
    if (ahora != previo) {
        previo = ahora;
        flag_reporte = true;
    }
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static const char *nombre_lado(borde_lado_t l) {
    switch (l) {
        case BORDE_IZQ:   return "IZQ";
        case BORDE_DER:   return "DER";
        case BORDE_AMBOS: return "AMBOS";
        default:          return "ninguno";
    }
}

static void imprimir_reporte(void) {
    borde_estado_t e;
    borde_obtener_estado(&e);
    const uint32_t t_ms = ticks_5ms * PERIODO_BASE_MS;

    printf("t=%7lu ms | crudo I=%u D=%u | filtrado I=%u D=%u -> vacio: %-7s | eventos I=%lu D=%lu\n",
           (unsigned long)t_ms,
           e.crudo_izq, e.crudo_der, e.vacio_izq, e.vacio_der,
           nombre_lado(borde_lado_actual()),
           (unsigned long)e.eventos_izq, (unsigned long)e.eventos_der);
}

static void iniciar(void) {
    stdio_init_all();
    borde_iniciar();
    sleep_ms(2000);

    printf("Prueba sensores anticaida: IZQ=GP%u DER=GP%u, OUT=%u significa VACIO\n",
           PIN_BORDE_IZQ, PIN_BORDE_DER, (unsigned)BORDE_NIVEL_VACIO);
    printf("Con el robot sobre el piso ambos deben marcar 'ninguno'. Acerca el sensor al borde de una mesa.\n");

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_reporte) {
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
        if (flag_reporte) {
            flag_reporte = false;
            imprimir_reporte();
        }
        dormir();
    }
}
