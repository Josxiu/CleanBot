#ifndef OBSTACULO_H
#define OBSTACULO_H
#include <stdbool.h>
#include <stdint.h>

/* Valores provisionales: ajustar con el robot montado y PA-02. */
#define TOF_UMBRAL_STOP_MM       100u
#define TOF_UMBRAL_LIBRE_MM      120u
#define TOF_MUESTRAS_LIBRE       2u
#define TOF_MAX_INVALIDAS        3u
#define TOF_CONFIRMAR_SIN_RETORNO 3u
/* Politica experimental en piso plano: permiso reducido, NO distancia medida. */
#ifndef TOF_PERMITIR_SIN_RETORNO
#define TOF_PERMITIR_SIN_RETORNO 1
#endif
#define TOF_MAX_SIN_VALIDO_US    100000u
#define TOF_MAX_SIN_MUESTRA_US   150000u

typedef enum {
    TOF_SIN_DATOS, TOF_LIBRE, TOF_OBSTACULO, TOF_NO_VALIDO, TOF_FALLO, TOF_SIN_RETORNO
} tof_estado_t;

typedef struct {
    tof_estado_t estado;
    uint16_t historial[3], filtrada_mm;
    unsigned n_hist, indice, libres, invalidas_seguidas, sin_retorno_seguidas;
    uint64_t ultima_muestra_us, ultima_valida_us;
    bool hay_valida;
} obstaculo_t;

void obstaculo_iniciar(obstaculo_t *o, uint64_t ahora);
void obstaculo_fallo(obstaculo_t *o);
void obstaculo_vigilar(obstaculo_t *o, uint64_t ahora);
void obstaculo_actualizar(obstaculo_t *o, bool valida, uint16_t mm, uint64_t ahora);
/* Candidato de retorno optico insuficiente observado; no prueba de distancia libre. */
bool obstaculo_codigo_sin_retorno(uint8_t bruto, uint16_t mm);
void obstaculo_actualizar_sin_retorno(obstaculo_t *o, uint64_t ahora);
bool obstaculo_puede_avanzar(const obstaculo_t *o, uint64_t ahora);
const char *obstaculo_nombre(tof_estado_t estado);
#endif
