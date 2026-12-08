/* Prueba en placa del parachoques (2 microinterruptores): estado filtrado y pulsaciones, sin motores. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "config.h"
#include "microinterruptores.h"
#include "systick.h"

#define TICKS_REPORTE   (250u / PERIODO_BASE_MS)

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_reporte = false;

static boton_t choque_izq;
static boton_t choque_der;
static uint32_t pulsos_izq = 0u;
static uint32_t pulsos_der = 0u;

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n_rep = 0u;

    boton_atender(&choque_izq);
    boton_atender(&choque_der);
    if (boton_fue_presionado(&choque_izq)) {
        pulsos_izq++;
        flag_reporte = true;    /* avisa de inmediato cada pulsacion */
    }
    if (boton_fue_presionado(&choque_der)) {
        pulsos_der++;
        flag_reporte = true;
    }
    if (++n_rep >= TICKS_REPORTE) {
        n_rep = 0u;
        flag_reporte = true;
    }
}

static void imprimir_reporte(void) {
    printf("t=%7lu ms | pulsado I=%u D=%u | pulsaciones I=%lu D=%lu\n",
           (unsigned long)(ticks_5ms * PERIODO_BASE_MS),
           (unsigned)boton_esta_presionado(&choque_izq),
           (unsigned)boton_esta_presionado(&choque_der),
           (unsigned long)pulsos_izq, (unsigned long)pulsos_der);
}

static void iniciar(void) {
    stdio_init_all();
    boton_iniciar(&choque_izq, GP_PARACHOQUES_IZQ, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    boton_iniciar(&choque_der, GP_PARACHOQUES_DER, PARACHOQUES_NIVEL_ACTIVO,
                  PARACHOQUES_CONFIRMA_MS / PERIODO_BASE_MS);
    sleep_ms(2000);

    printf("Prueba parachoques: IZQ=GP%u DER=GP%u, pulsado = nivel %u\n",
           (unsigned)GP_PARACHOQUES_IZQ, (unsigned)GP_PARACHOQUES_DER,
           (unsigned)PARACHOQUES_NIVEL_ACTIVO);
    printf("Suelto debe marcar 0; al apretar cada lado, 1 y una pulsacion mas.\n");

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
