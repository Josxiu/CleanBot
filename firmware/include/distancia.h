#ifndef DISTANCIA_H
#define DISTANCIA_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "hardware/i2c.h"
#define TOF_ADDR 0x29u
#define TOF_MODEL_ID 0xEEu
#define TOF_REG_ID 0xC0u

typedef struct {
    i2c_inst_t *bus;
    uint8_t stop_variable;
    const char *etapa;
} distancia_t;

typedef struct {
    uint16_t mm;
    uint8_t estado_bruto;
    uint32_t espera_us;
    bool candidata;
} muestra_t;

bool distancia_leer(distancia_t *d, uint8_t reg, uint8_t *datos, size_t n);
bool distancia_iniciar(distancia_t *d);
/* Modo continuo: iniciar una vez, consultar y leer sin esperar conversion. */
bool distancia_continua_iniciar(distancia_t *d);
bool distancia_resultado_listo(distancia_t *d, bool *listo);
bool distancia_continua_leer(distancia_t *d, muestra_t *m);
#endif
