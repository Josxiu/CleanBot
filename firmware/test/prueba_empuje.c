/* Prueba en placa: con los motores apagados, se empuja el robot a mano y se guarda en flash lo que cuentan los encoders. */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

#include "config.h"
#include "systick.h"
#include "traccion.h"

#define MIN_GUARDAR_MM  50.0f       /* empuje minimo para guardar (no borra el registro con un toque) */
#define QUIETO_MS       3000u       /* quieto este tiempo tras empujar: guarda */
#define PASO_MS         100u        /* una muestra cada 100 ms (~40 s de registro) */
#define REPETIR_MS      10000u      /* imprime el registro guardado cada 10 s */
#define TICKS_PASO      (PASO_MS / PERIODO_BASE_MS)

#define REG_OFFSET      (PICO_FLASH_SIZE_BYTES - 2u * FLASH_SECTOR_SIZE)   /* aparte del de prueba_metro */
#define REG_MAGICO      0x454D5055u
#define REG_MAX         ((FLASH_SECTOR_SIZE - sizeof(cabecera_t)) / sizeof(muestra_t))

typedef struct {
    uint16_t t_100ms;
    int16_t  a_mm, b_mm;    /* avance acumulado de cada rueda */
    int16_t  pulsos_vuelta; /* sin usar: reserva */
} muestra_t;

typedef struct {
    uint32_t magico;
    uint32_t n;
    float    a_mm, b_mm;
} cabecera_t;

static volatile uint32_t ticks_5ms = 0u;
static volatile bool flag_tick_5ms = false;
static bool flag_paso = false;
static float a_mm = 0.0f, b_mm = 0.0f;
static bool empujando = false;
static bool guardado = false;
static uint32_t quieto_ms = 0u;
static uint32_t desde_volcado_ms = 0u;
static uint32_t n_paso = 0u;
static uint8_t sector[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));
static cabecera_t *const cab = (cabecera_t *)sector;
static muestra_t *const reg = (muestra_t *)(sector + sizeof(cabecera_t));

/* ISR del SysTick (cada 5 ms): solo cuenta y levanta bandera. */
static void al_systick(void) {
    ticks_5ms++;
    flag_tick_5ms = true;
}

static void atender_tick(void) {
    static uint32_t n = 0u;
    if (++n >= TICKS_PASO) {
        n = 0u;
        flag_paso = true;
    }
}

static void pitar(uint32_t ms) {
    gpio_put(GP_BUZZER, 1);
    sleep_ms(ms);
    gpio_put(GP_BUZZER, 0);
}

static void volcar_registro(void) {
    const cabecera_t *c = (const cabecera_t *)(XIP_BASE + REG_OFFSET);
    const muestra_t *m = (const muestra_t *)(XIP_BASE + REG_OFFSET + sizeof(cabecera_t));
    if (c->magico != REG_MAGICO || c->n > REG_MAX) {
        printf("No hay registro de empuje guardado\n");
        return;
    }
    printf("=== EMPUJE GUARDADO: %lu muestras, rueda A=%.1f mm, rueda B=%.1f mm, promedio=%.1f mm ===\n",
           (unsigned long)c->n, c->a_mm, c->b_mm, 0.5f * (c->a_mm + c->b_mm));
    printf("t_s,a_mm,b_mm\n");
    for (uint32_t i = 0u; i < c->n; i++) {
        printf("%.1f,%d,%d\n", m[i].t_100ms * 0.1f, m[i].a_mm, m[i].b_mm);
    }
    printf("=== FIN DEL REGISTRO ===\n");
}

/* Escribe el registro con el robot quieto (bloquea unos ms, aceptable en esta prueba). */
static void guardar_registro(void) {
    cab->magico = REG_MAGICO;
    cab->a_mm = a_mm;
    cab->b_mm = b_mm;
    const uint32_t estado = save_and_disable_interrupts();
    flash_range_erase(REG_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(REG_OFFSET, sector, FLASH_SECTOR_SIZE);
    restore_interrupts(estado);
    printf("Guardado: A=%.1f mm B=%.1f mm\n", a_mm, b_mm);
    pitar(400);                     /* aviso: ya quedo guardado */
}

static void paso(void) {
    traccion_estado_t tr;
    traccion_atender();
    traccion_obtener_estado(&tr);
    a_mm += tr.ds_a;
    b_mm += tr.ds_b;
    const bool se_mueve = (tr.ds_a != 0.0f) || (tr.ds_b != 0.0f);

    if (!empujando && se_mueve) {
        empujando = true;           /* primer movimiento: empieza el registro */
        n_paso = 0u;
        memset(sector, 0xFF, sizeof(sector));
        cab->n = 0u;
        printf("Empieza el empuje\n");
    }
    if (empujando && !guardado) {
        if (cab->n < REG_MAX) {
            reg[cab->n].t_100ms = (uint16_t)n_paso;
            reg[cab->n].a_mm = (int16_t)a_mm;
            reg[cab->n].b_mm = (int16_t)b_mm;
            reg[cab->n].pulsos_vuelta = 0;
            cab->n++;
        }
        n_paso++;
        quieto_ms = se_mueve ? 0u : quieto_ms + PASO_MS;
        if (quieto_ms >= QUIETO_MS && 0.5f * (a_mm + b_mm) >= MIN_GUARDAR_MM) {
            guardar_registro();
            guardado = true;
        }
    }
    desde_volcado_ms += PASO_MS;
    if (desde_volcado_ms >= REPETIR_MS) {
        desde_volcado_ms = 0u;
        printf("Ahora: A=%.1f mm B=%.1f mm\n", a_mm, b_mm);
        volcar_registro();
    }
}

static void iniciar(void) {
    stdio_init_all();
    traccion_iniciar();
    traccion_habilitar(false);      /* motores apagados: solo se leen los encoders */
    gpio_init(GP_BUZZER);
    gpio_set_dir(GP_BUZZER, GPIO_OUT);
    gpio_put(GP_BUZZER, 0);
    sleep_ms(500);
    pitar(100);                     /* aviso: lista para empujar */
    printf("Prueba de empuje: empuja el robot y dejalo quieto 3 s para guardar\n");

    systick_configurar(clock_get_hz(clk_sys) / 1000u * PERIODO_BASE_MS);
    systick_registrar_callback(al_systick);
    systick_fijar_prioridad(PRIORIDAD_SYSTICK);
    systick_iniciar(true);
}

static void dormir(void) {
    const uint32_t estado = save_and_disable_interrupts();
    if (!flag_tick_5ms && !flag_paso) {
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
        if (flag_paso) {
            flag_paso = false;
            paso();
        }
        dormir();
    }
}
