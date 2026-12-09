#ifndef EVASION_H
#define EVASION_H
#include "obstaculo.h"

/* Entrada de navegación: una instantánea del ToF, sin dependencia del SDK. */
typedef struct {
    tof_estado_t estado;
    bool valida, permiso;
    uint16_t mm;
    uint32_t muestras, edad_ms;
} navegacion_tof_t;

typedef enum {
    EV_INACTIVA, EV_FRENO, EV_GIRO_LATERAL, EV_VERIFICAR_LATERAL,
    EV_PASO, EV_FRENO_RETORNO, EV_GIRO_RETORNO, EV_VERIFICAR_RETORNO,
    EV_FIN, EV_ABORTO
} evasion_fase_t;

typedef enum { EV_PARAR, EV_AVANZAR, EV_GIRAR } evasion_accion_t;

typedef struct {
    evasion_fase_t fase;
    float rumbo_base, rumbo_objetivo, recorrido;
    int sentido;
    bool alternativo;
    bool saliendo_cercana;      /* gira al lado opuesto para alejarse de un obstaculo < 40 mm */
    uint64_t inicio_us, fase_us;
    uint32_t muestra_anterior;
    unsigned libres;
} evasion_t;

/* Inicia el cambio de carril desde rumbo planeado; permitir_alternativo prueba el otro lado si falla. */
void evasion_iniciar(evasion_t *e, float rumbo, int sentido,
                     bool permitir_alternativo, uint64_t ahora);
/* Retoma un cambio de carril pausado antes de completar el paso lateral. */
void evasion_reanudar_lateral(evasion_t *e, float rumbo, int sentido,
                              bool alternativo, float recorrido, uint64_t ahora);
/* Retoma un cambio de carril pausado tras completar el paso lateral. */
void evasion_reanudar_retorno(evasion_t *e, float rumbo, int sentido, uint64_t ahora);
/* ds es el avance de odometria del ultimo paso; cero en supervision rapida. */
evasion_accion_t evasion_atender(evasion_t *e, const navegacion_tof_t *t,
                                 float ds, uint64_t ahora);
/* Pasa a verificacion cuando el giro en curso llega a su objetivo. */
void evasion_giro_terminado(evasion_t *e, const navegacion_tof_t *t, uint64_t ahora);
const char *evasion_nombre(evasion_fase_t f);
#endif
