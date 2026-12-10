/** @file obstaculo.h
 * @brief Logica de obstaculo del ToF: histeresis, mediana de 3, vigencia y sin retorno.
 */
#ifndef OBSTACULO_H
#define OBSTACULO_H

#include <stdbool.h>
#include <stdint.h>

/** Umbrales y tiempos de vigencia del detector de obstaculos. */
#define TOF_UMBRAL_STOP_MM          100u
#define TOF_UMBRAL_LIBRE_MM         150u
#define TOF_MUESTRAS_LIBRE          2u
#define TOF_MAX_INVALIDAS           3u
#define TOF_CONFIRMAR_SIN_RETORNO   3u
#ifndef TOF_PERMITIR_SIN_RETORNO
#define TOF_PERMITIR_SIN_RETORNO    1
#endif
#define TOF_MAX_SIN_VALIDO_US       100000u
#define TOF_MAX_SIN_MUESTRA_US      150000u

typedef enum {
    TOF_SIN_DATOS = 0,
    TOF_LIBRE,
    TOF_OBSTACULO,
    TOF_NO_VALIDO,
    TOF_FALLO,
    TOF_SIN_RETORNO
} tof_estado_t;

typedef struct {
    tof_estado_t estado;
    uint16_t     historial[3], filtrada_mm;
    unsigned     n_hist, indice, libres, invalidas_seguidas, sin_retorno_seguidas;
    uint64_t     ultima_muestra_us, ultima_valida_us;
    bool         hay_valida;
} obstaculo_t;

/** Inicializa el detector sin datos previos. */
void obstaculo_iniciar(obstaculo_t *o, uint64_t ahora);

/** Enclava el estado de fallo hasta reiniciar el modulo. */
void obstaculo_fallo(obstaculo_t *o);

/** Comprueba vencimiento de muestras (150 ms) y lecturas validas (100 ms). */
void obstaculo_vigilar(obstaculo_t *o, uint64_t ahora);

/** Procesa una muestra normal (valida o invalida) y actualiza el estado. */
void obstaculo_actualizar(obstaculo_t *o, bool valida, uint16_t mm, uint64_t ahora);

/** Identifica los centinelas 8190/8191 de retorno optico insuficiente. */
bool obstaculo_codigo_sin_retorno(uint8_t bruto, uint16_t mm);

/** Procesa una muestra de sin retorno confirmado (marcha reducida). */
void obstaculo_actualizar_sin_retorno(obstaculo_t *o, uint64_t ahora);

/** Indica si el estado y la vigencia permiten avanzar. */
bool obstaculo_puede_avanzar(const obstaculo_t *o, uint64_t ahora);

/** Nombre legible del estado del ToF para telemetria. */
const char *obstaculo_nombre(tof_estado_t estado);

#endif /* OBSTACULO_H */
