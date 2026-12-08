/* Cambio de carril reactivo con ToF (acepta SIN_RETORNO confirmado a marcha reducida). */
#include "evasion.h"
#include "config.h"

#include <math.h>
#include <string.h>

static void cambiar(evasion_t *e, evasion_fase_t fase, uint64_t ahora,
                    uint32_t muestra) {
    e->fase = fase;
    e->fase_us = ahora;
    e->muestra_anterior = muestra;
    e->libres = 0u;
}

void evasion_iniciar(evasion_t *e, float rumbo, int sentido, uint64_t ahora) {
    memset(e, 0, sizeof(*e));
    e->rumbo_base = rumbo;
    e->sentido = (sentido < 0) ? -1 : 1;
    e->rumbo_objetivo = rumbo + 90.0f * (float)e->sentido;
    e->inicio_us = ahora;
    cambiar(e, EV_FRENO, ahora, 0u);
}

static bool cercana(const navegacion_tof_t *t) {
    return t->valida && t->edad_ms < 100u && t->mm < EVASION_MIN_GIRO_MM;
}

/* Dos resultados distintos con permiso, posteriores al asentamiento del giro. */
static bool confirmar(evasion_t *e, const navegacion_tof_t *t, uint64_t ahora) {
    if (ahora - e->fase_us < EVASION_ASENTAR_US) {
        e->muestra_anterior = t->muestras;
        e->libres = 0u;
        return false;
    }
    if (t->muestras != e->muestra_anterior) {
        e->muestra_anterior = t->muestras;
        const bool libre = (t->valida && t->mm >= TOF_UMBRAL_LIBRE_MM)
                        || (t->estado == TOF_SIN_RETORNO);
        if (t->permiso && t->edad_ms < 100u && libre) {
            e->libres++;
        } else {
            e->libres = 0u;
        }
    }
    if (!t->permiso) {
        e->libres = 0u;
    }
    return e->libres >= 2u;
}

evasion_accion_t evasion_atender(evasion_t *e, const navegacion_tof_t *t,
                                 float yaw, float ds, uint64_t ahora) {
    if (e->fase == EV_INACTIVA || e->fase == EV_FIN || e->fase == EV_ABORTO) {
        return EV_PARAR;
    }
    if (t->estado == TOF_FALLO || t->estado == TOF_SIN_DATOS
        || cercana(t) || !isfinite(yaw) || !isfinite(ds)
        || (ahora - e->inicio_us >= EVASION_TOTAL_US)) {
        e->fase = EV_ABORTO;
        return EV_PARAR;
    }

    const uint64_t elapsed = ahora - e->fase_us;
    switch (e->fase) {
        case EV_FRENO:
        case EV_FRENO_RETORNO:
            if (elapsed >= EVASION_ASENTAR_US) {
                const evasion_fase_t sig = (e->fase == EV_FRENO)
                                         ? EV_GIRO_LATERAL : EV_GIRO_RETORNO;
                cambiar(e, sig, ahora, t->muestras);
            }
            return EV_PARAR;

        case EV_GIRO_LATERAL:
        case EV_GIRO_RETORNO:
            if (elapsed >= EVASION_GIRO_MAX_US) {
                e->fase = EV_ABORTO;
                return EV_PARAR;
            }
            if (fabsf(e->rumbo_objetivo - yaw) <= GIRO_TOLERANCIA_DEG) {
                const evasion_fase_t sig = (e->fase == EV_GIRO_LATERAL)
                                         ? EV_VERIFICAR_LATERAL : EV_VERIFICAR_RETORNO;
                cambiar(e, sig, ahora, t->muestras);
                return EV_PARAR;
            }
            return EV_GIRAR;

        case EV_VERIFICAR_LATERAL:
            if (confirmar(e, t, ahora)) {
                e->recorrido = 0.0f;
                cambiar(e, EV_PASO, ahora, t->muestras);
            } else if (elapsed >= EVASION_VERIFICAR_US
                       || (elapsed >= EVASION_ASENTAR_US && t->valida && t->mm < TOF_UMBRAL_STOP_MM)) {
                if (e->alternativo) {
                    e->fase = EV_ABORTO;
                    return EV_PARAR;
                }
                e->alternativo = true;
                e->sentido = -e->sentido;
                e->rumbo_objetivo = e->rumbo_base + 90.0f * (float)e->sentido;
                cambiar(e, EV_FRENO, ahora, t->muestras);
            }
            return EV_PARAR;

        case EV_PASO:
            if (elapsed >= EVASION_PASO_MAX_US || (t->valida && t->mm < TOF_UMBRAL_STOP_MM)) {
                e->fase = EV_ABORTO;
                return EV_PARAR;
            }
            if (!t->permiso) {
                return EV_PARAR;
            }
            if (ds > 0.0f) {
                e->recorrido += ds;
            }
            if (e->recorrido >= CARRIL_PASO_MM) {
                e->rumbo_objetivo = e->rumbo_base + 180.0f * (float)e->sentido;
                cambiar(e, EV_FRENO_RETORNO, ahora, t->muestras);
                return EV_PARAR;
            }
            return EV_AVANZAR;

        case EV_VERIFICAR_RETORNO:
            if (confirmar(e, t, ahora)) {
                e->fase = EV_FIN;
            } else if (elapsed >= EVASION_VERIFICAR_US
                       || (elapsed >= EVASION_ASENTAR_US && t->valida && t->mm < TOF_UMBRAL_STOP_MM)) {
                e->fase = EV_ABORTO;
            }
            return EV_PARAR;

        default:
            e->fase = EV_ABORTO;
            return EV_PARAR;
    }
}

const char *evasion_nombre(evasion_fase_t f) {
    switch (f) {
        case EV_INACTIVA:          return "INACTIVA";
        case EV_FRENO:             return "FRENO";
        case EV_GIRO_LATERAL:      return "GIRO_LATERAL";
        case EV_VERIFICAR_LATERAL: return "VERIFICAR_LATERAL";
        case EV_PASO:              return "PASO_LATERAL";
        case EV_FRENO_RETORNO:     return "FRENO_RETORNO";
        case EV_GIRO_RETORNO:      return "GIRO_RETORNO";
        case EV_VERIFICAR_RETORNO: return "VERIFICAR_RETORNO";
        case EV_FIN:               return "FIN";
        case EV_ABORTO:            return "ABORTO";
        default:                   return "?";
    }
}
