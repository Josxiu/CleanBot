/** @file distancia.c
 * @brief Driver VL53L0X: inicializacion (Adafruit 2017 / Pololu 2017-2022) e I2C0 por IRQ.
 */
#include "distancia.h"
#include "config.h"

#include <string.h>
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define IO_US       5000u
#define ESPERA_US   500000u
#define N_BYTES     12u

typedef struct {
    uint8_t reg;
    uint8_t val;
} par_t;

typedef enum {
    I2C_FASE_LIBRE = 0,
    I2C_FASE_LEYENDO,
    I2C_FASE_LIMPIANDO
} i2c_fase_t;

/** Banderas compartidas con isr_i2c_tof. */
volatile bool flag_tof_i2c = false;
static volatile bool tof_i2c_aborto = false;

static i2c_inst_t *bus_activo = NULL;
static i2c_fase_t fase_i2c = I2C_FASE_LIBRE;
static uint64_t t_inicio_us = 0u;

/** --- I2C bloqueante: usado exclusivamente dentro de distancia_iniciar() --- */

static bool leer_init(distancia_t *d, uint8_t reg, uint8_t *datos, size_t n) {
    if (i2c_write_timeout_us(d->bus, TOF_ADDR, &reg, 1, true, IO_US) != 1) {
        return false;
    }
    return i2c_read_timeout_us(d->bus, TOF_ADDR, datos, n, false, IO_US) == (int)n;
}

static bool escribir_init(distancia_t *d, uint8_t reg, const uint8_t *datos, size_t n) {
    uint8_t buf[8];
    if (n > sizeof(buf) - 1u) {
        return false;
    }
    buf[0] = reg;
    memcpy(buf + 1, datos, n);
    return i2c_write_timeout_us(d->bus, TOF_ADDR, buf, n + 1u, false, IO_US) == (int)(n + 1u);
}

static bool w(distancia_t *d, uint8_t reg, uint8_t val) {
    return escribir_init(d, reg, &val, 1u);
}

static bool w16(distancia_t *d, uint8_t reg, uint16_t val) {
    const uint8_t b[2] = { (uint8_t)(val >> 8), (uint8_t)val };
    return escribir_init(d, reg, b, 2u);
}

static bool modificar(distancia_t *d, uint8_t reg, uint8_t quitar, uint8_t poner) {
    uint8_t v = 0u;
    if (!leer_init(d, reg, &v, 1u)) {
        return false;
    }
    return w(d, reg, (uint8_t)((v & ~quitar) | poner));
}

static bool secuencia(distancia_t *d, const par_t *p, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        if (!w(d, p[i].reg, p[i].val)) {
            return false;
        }
    }
    return true;
}

#define SEC(d, ...) secuencia(d, (const par_t[]){ __VA_ARGS__ }, \
                    sizeof((const par_t[]){ __VA_ARGS__ }) / sizeof(par_t))
#define CHECK(x) do { if (!(x)) { return false; } } while (0)

static bool esperar(distancia_t *d, uint8_t reg, uint8_t mask, bool activo) {
    const uint64_t inicio = time_us_64();
    do {
        uint8_t v = 0u;
        if (!leer_init(d, reg, &v, 1u)) {
            return false;
        }
        if (((v & mask) != 0u) == activo) {
            return true;
        }
        sleep_us(500);
    } while (time_us_64() - inicio < ESPERA_US);
    return false;
}

static bool spads(distancia_t *d) {
    uint8_t info = 0u;
    uint8_t mapa[6];
    CHECK(SEC(d, {0x80, 1}, {0xFF, 1}, {0x00, 0}, {0xFF, 6}));
    CHECK(modificar(d, 0x83, 0, 4));
    CHECK(SEC(d, {0xFF, 7}, {0x81, 1}, {0x80, 1}, {0x94, 0x6B}, {0x83, 0}));
    CHECK(esperar(d, 0x83, 0xFF, true));
    CHECK(w(d, 0x83, 1));
    CHECK(leer_init(d, 0x92, &info, 1u));
    CHECK(SEC(d, {0x81, 0}, {0xFF, 6}));
    CHECK(modificar(d, 0x83, 4, 0));
    CHECK(SEC(d, {0xFF, 1}, {0x00, 1}, {0xFF, 0}, {0x80, 0}));
    CHECK(leer_init(d, 0xB0, mapa, 6u));
    CHECK(SEC(d, {0xFF, 1}, {0x4F, 0}, {0x4E, 0x2C}, {0xFF, 0}, {0xB6, 0xB4}));

    const unsigned primero = (info & 0x80u) ? 12u : 0u;
    const unsigned total = info & 0x7Fu;
    unsigned usados = 0u;
    for (unsigned i = 0u; i < 48u; i++) {
        const uint8_t bit = (uint8_t)(1u << (i % 8u));
        if (i < primero || usados == total) {
            mapa[i / 8u] &= (uint8_t)~bit;
        } else if ((mapa[i / 8u] & bit) != 0u) {
            usados++;
        }
    }
    CHECK(total > 0u && usados == total);
    return escribir_init(d, 0xB0, mapa, 6u);
}

static bool calibrar(distancia_t *d, uint8_t cfg_val, uint8_t vhv) {
    CHECK(w(d, 0x01, cfg_val));
    CHECK(w(d, 0x00, (uint8_t)(1u | vhv)));
    CHECK(esperar(d, 0x13, 7u, true));
    CHECK(w(d, 0x0B, 1));
    return w(d, 0x00, 0);
}

/** Tabla de ajustes internos del fabricante VL53L0X. */
static const par_t AJUSTES[] = {
    {0xFF, 1}, {0x00, 0}, {0xFF, 0}, {0x09, 0}, {0x10, 0}, {0x11, 0}, {0x24, 1}, {0x25, 0xFF}, {0x75, 0},
    {0xFF, 1}, {0x4E, 0x2C}, {0x48, 0}, {0x30, 0x20}, {0xFF, 0}, {0x30, 9}, {0x54, 0}, {0x31, 4}, {0x32, 3},
    {0x40, 0x83}, {0x46, 0x25}, {0x60, 0}, {0x27, 0}, {0x50, 6}, {0x51, 0}, {0x52, 0x96}, {0x56, 8}, {0x57, 0x30},
    {0x61, 0}, {0x62, 0}, {0x64, 0}, {0x65, 0}, {0x66, 0xA0}, {0xFF, 1}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
    {0x4A, 0}, {0xFF, 0}, {0x7A, 0x0A}, {0x7B, 0}, {0x78, 0x21}, {0xFF, 1}, {0x23, 0x34}, {0x42, 0},
    {0x44, 0xFF}, {0x45, 0x26}, {0x46, 5}, {0x40, 0x40}, {0x0E, 6}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0},
    {0x34, 3}, {0x35, 0x44}, {0xFF, 1}, {0x31, 4}, {0x4B, 9}, {0x4C, 5}, {0x4D, 4}, {0xFF, 0},
    {0x44, 0}, {0x45, 0x20}, {0x47, 8}, {0x48, 0x28}, {0x67, 0}, {0x70, 4}, {0x71, 1}, {0x72, 0xFE}, {0x76, 0},
    {0x77, 0}, {0xFF, 1}, {0x0D, 1}, {0xFF, 0}, {0x80, 1}, {0x01, 0xF8}, {0xFF, 1}, {0x8E, 1}, {0x00, 1}, {0xFF, 0}, {0x80, 0}
};

static uint32_t macro_ns(unsigned pclks) {
    return (2304u * pclks * 1655u + 500u) / 1000u;
}

static uint32_t a_us(uint32_t mclks, unsigned pclks) {
    const uint32_t m = macro_ns(pclks);
    return (mclks * m + m / 2u) / 1000u;
}

static uint16_t codificar(uint32_t mclks) {
    unsigned e = 0u;
    uint32_t v = mclks ? (mclks - 1u) : 0u;
    while (v > 255u) {
        v >>= 1;
        e++;
    }
    return (uint16_t)((e << 8) | v);
}

static bool presupuesto(distancia_t *d) {
    const uint32_t usado = 1320u + 960u + 2u * (a_us(38u, 14u) + 690u)
                         + a_us(151u, 14u) + 660u + 550u;
    const uint32_t m = macro_ns(10u);
    CHECK(usado < 33000u);
    const uint32_t final_mclks = ((33000u - usado) * 1000u + m / 2u) / m + 151u;
    return w16(d, 0x71, codificar(final_mclks));
}

/** --- ISR de I2C0: sin bucles, enclava TX_ABRT y levanta flag_tof_i2c --- */

static void isr_i2c_tof(void) {
    i2c_hw_t *hw = i2c_get_hw(bus_activo);
    if ((hw->intr_stat & I2C_IC_INTR_STAT_R_TX_ABRT_BITS) != 0u) {
        tof_i2c_aborto = true;
    }
    (void)hw->clr_tx_abrt;
    (void)hw->clr_stop_det;
    flag_tof_i2c = true;
}

bool distancia_iniciar(distancia_t *d) {
    const uint irq_i2c = (d->bus == i2c0) ? I2C0_IRQ : I2C1_IRQ;
    irq_set_enabled(irq_i2c, false);

    uint8_t id = 0u;
    d->etapa = "identificacion";
    CHECK(leer_init(d, 0xC0, &id, 1u) && id == TOF_MODEL_ID);
    d->etapa = "configuracion inicial";
    CHECK(modificar(d, 0x89, 0, 1));
    CHECK(SEC(d, {0x88, 0}, {0x80, 1}, {0xFF, 1}, {0x00, 0}));
    CHECK(leer_init(d, 0x91, &d->stop_variable, 1u));
    CHECK(SEC(d, {0x00, 1}, {0xFF, 0}, {0x80, 0}));
    CHECK(modificar(d, 0x60, 0, 0x12));
    CHECK(w16(d, 0x44, 32u));
    CHECK(w(d, 0x01, 0xFF));
    d->etapa = "SPAD";
    CHECK(spads(d));
    d->etapa = "ajustes internos";
    CHECK(secuencia(d, AJUSTES, sizeof(AJUSTES) / sizeof(AJUSTES[0])));
    CHECK(w(d, 0x0A, 4));
    CHECK(modificar(d, 0x84, 0x10, 0));
    CHECK(w(d, 0x0B, 1));
    CHECK(w(d, 0x01, 0xE8));
    CHECK(presupuesto(d));
    d->etapa = "calibracion VHV";
    CHECK(calibrar(d, 1u, 0x40u));
    d->etapa = "calibracion fase";
    CHECK(calibrar(d, 2u, 0u));
    CHECK(w(d, 0x01, 0xE8));
    d->etapa = "inicio continuo";
    CHECK(SEC(d, {0x80, 1}, {0xFF, 1}, {0x00, 0}, {0x91, d->stop_variable},
              {0x00, 1}, {0xFF, 0}, {0x80, 0}));
    CHECK(w(d, 0x0B, 1));
    CHECK(w(d, 0x00, 2));

    /* Configura I2C0 por interrupcion para lecturas no bloqueantes en operacion. */
    bus_activo = d->bus;
    i2c_hw_t *hw = i2c_get_hw(d->bus);
    hw->enable = 0u;
    hw->tar = TOF_ADDR;
    hw->enable = 1u;
    hw->intr_mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS;
    (void)hw->clr_intr;

    flag_tof_i2c = false;
    tof_i2c_aborto = false;
    fase_i2c = I2C_FASE_LIBRE;

    irq_set_exclusive_handler(irq_i2c, isr_i2c_tof);
    irq_set_priority(irq_i2c, PRIORIDAD_IRQ_I2C);
    irq_set_enabled(irq_i2c, true);
    d->etapa = "continuo";
    return true;
}

bool distancia_pedir_lectura(distancia_t *d) {
    if (fase_i2c != I2C_FASE_LIBRE) {
        return false;
    }
    fase_i2c = I2C_FASE_LEYENDO;
    t_inicio_us = time_us_64();

    /* 13 comandos en FIFO TX (capacidad 16): registro 0x14 + 12 lecturas. */
    i2c_hw_t *hw = i2c_get_hw(d->bus);
    hw->data_cmd = 0x14u;
    for (uint32_t i = 0u; i < N_BYTES; i++) {
        uint32_t cmd = I2C_IC_DATA_CMD_CMD_BITS;
        if (i == 0u) {
            cmd |= I2C_IC_DATA_CMD_RESTART_BITS;
        }
        if (i == N_BYTES - 1u) {
            cmd |= I2C_IC_DATA_CMD_STOP_BITS;
        }
        hw->data_cmd = cmd;
    }
    return true;
}

distancia_evento_t distancia_atender_i2c(distancia_t *d, muestra_t *m) {
    if (!flag_tof_i2c) {
        return DIST_EVENTO_NADA;
    }

    const uint32_t irq = save_and_disable_interrupts();
    flag_tof_i2c = false;
    const bool aborto = tof_i2c_aborto;
    tof_i2c_aborto = false;
    restore_interrupts(irq);

    i2c_hw_t *hw = i2c_get_hw(d->bus);
    if (fase_i2c == I2C_FASE_LEYENDO) {
        if (aborto || hw->rxflr != N_BYTES) {
            while (hw->rxflr > 0u) {
                (void)hw->data_cmd;
            }
            fase_i2c = I2C_FASE_LIBRE;
            d->etapa = "lectura_i2c";
            return DIST_EVENTO_ERROR;
        }

        uint8_t datos[N_BYTES];
        for (uint32_t i = 0u; i < N_BYTES; i++) {
            datos[i] = (uint8_t)hw->data_cmd;
        }
        memset(m, 0, sizeof(*m));
        m->mm = (uint16_t)((datos[10] << 8) | datos[11]);
        m->estado_bruto = (datos[0] >> 3) & 0x0Fu;
        m->espera_us = (uint32_t)(time_us_64() - t_inicio_us);
        /* Estado 11 con mm > 2000 (hasta 8189) es libre lejano; 0 y 8190/8191 son invalidos. */
        m->candidata = (m->estado_bruto == 11u) && (m->mm > 0u) && (m->mm < 8190u);

        /* Fase 2: escribir {0x0B, 0x01} para liberar GPIO1 (GP8) sin bloquear. */
        fase_i2c = I2C_FASE_LIMPIANDO;
        hw->data_cmd = 0x0Bu;
        hw->data_cmd = 0x01u | I2C_IC_DATA_CMD_STOP_BITS;
        d->etapa = "continuo";
        return DIST_EVENTO_MUESTRA;
    }

    if (fase_i2c == I2C_FASE_LIMPIANDO) {
        fase_i2c = I2C_FASE_LIBRE;
        if (aborto) {
            while (hw->rxflr > 0u) {
                (void)hw->data_cmd;
            }
            d->etapa = "limpiar_irq";
            return DIST_EVENTO_ERROR;
        }
    }
    return DIST_EVENTO_NADA;
}

bool distancia_ocupado(void) {
    return fase_i2c != I2C_FASE_LIBRE;
}

void distancia_deshabilitar_irq(distancia_t *d) {
    if (d && d->bus) {
        irq_set_enabled((d->bus == i2c0) ? I2C0_IRQ : I2C1_IRQ, false);
    }
    fase_i2c = I2C_FASE_LIBRE;
    flag_tof_i2c = false;
    tof_i2c_aborto = false;
}
