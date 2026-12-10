/** @file tof.h
 * @brief Servicio de distancia ToF VL53L0X: orquesta distancia.c, obstaculo.c y GP8 por IRQ.
 */
#ifndef CLEANBOT_TOF_H
#define CLEANBOT_TOF_H

#include "distancia.h"
#include "obstaculo.h"
#include "hardware/i2c.h"

/** Bandera levantada por isr_tof_gpio (GP8, flanco de bajada). */
extern volatile bool flag_tof_dato;

typedef struct {
    i2c_inst_t *bus;
    unsigned    sda, scl, irq;
    uint32_t    frecuencia_hz;
} tof_config_t;

typedef struct {
    tof_estado_t estado;
    bool         valida, puede_avanzar;
    uint16_t     raw_mm, filtro_mm;
    uint8_t      estado_bruto;
    uint32_t     irq, muestras, invalidas, invalidas_seguidas, por_nivel;
    uint32_t     intervalo_us, lectura_us, edad_valida_ms, frecuencia_hz;
    const char  *motivo;
} tof_info_t;

/** Inicializa una sola vez dentro de iniciar() (puede bloquear). */
bool tof_iniciar(const tof_config_t *config);

/** Atiende las banderas flag_tof_i2c y flag_tof_dato sin bloquear (desde main). */
void tof_atender(void);

/** Comprueba vencimiento (150 ms) y respaldo por nivel de GP8 sin bloquear. */
void tof_vigilar(void);

/** Consulta el permiso frontal actual. */
bool tof_puede_avanzar(void);

/** Copia la telemetria del sensor desde main. */
void tof_obtener_estado(tof_info_t *out);

#endif /* CLEANBOT_TOF_H */
