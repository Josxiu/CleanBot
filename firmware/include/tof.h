#ifndef CLEANBOT_TOF_H
#define CLEANBOT_TOF_H
#include "obstaculo.h"
#include "hardware/i2c.h"

/* I2C0 reservado para ToF; la IMU usa I2C1. Pines coordinables en config.h. */
typedef struct {
    i2c_inst_t *bus;
    unsigned sda, scl, irq;
    uint32_t frecuencia_hz;
} tof_config_t;

typedef struct {
    tof_estado_t estado;
    bool valida, puede_avanzar;
    uint16_t raw_mm, filtro_mm;
    uint8_t estado_bruto;
    uint32_t irq, muestras, invalidas, invalidas_seguidas, por_nivel;
    uint32_t intervalo_us, lectura_us, edad_valida_ms, frecuencia_hz; /* edad del ultimo permiso util (incluye sin retorno confirmado) */
    const char *motivo;
} tof_info_t;

/** Inicializar una sola vez, con los actuadores desactivados. Puede bloquear. */
bool tof_iniciar(const tof_config_t *config);
/** Atender desde main, con frecuencia alta; ISR solo registra eventos. */
void tof_atender(void);
/** Comprobar vencimiento de datos sin iniciar operaciones I2C. */
void tof_vigilar(void);
/** Consultar permiso frontal; no sustituye otras protecciones del robot. */
bool tof_puede_avanzar(void);
/** Copiar telemetria desde main (no desde una ISR ni otro nucleo). */
void tof_obtener_estado(tof_info_t *out);
#endif
