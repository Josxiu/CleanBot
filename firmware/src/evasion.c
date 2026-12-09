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

static evasion_accion_t abortar(evasion_t *e) {
    e->fase = EV_ABORTO;
    return EV_PARAR;
}

/* En el primer cambio de carril prueba el lado opuesto antes de terminar el recorrido. */
static evasion_accion_t intentar_opuesto(evasion_t *e, const navegacion_tof_t *t,
                                         bool por_cercana, uint64_t ahora) {
    if (e->alternativo) {
        return abortar(e);
    }
    e->alternativo = true;
    e->saliendo_cercana = por_cercana;
    e->sentido = -e->sentido;
    e->recorrido = 0.0f;
    e->rumbo_objetivo = e->rumbo_base + 90.0f * (float)e->sentido;
    cambiar(e, EV_FRENO, ahora, t->muestras);
    return EV_PARAR;
}

void evasion_iniciar(evasion_t *e, float rumbo, int sentido,
                     bool permitir_alternativo, uint64_t ahora) {
    memset(e, 0, sizeof(*e));
    e->rumbo_base = rumbo;
    e->sentido = (sentido < 0) ? -1 : 1;
    e->alternativo = !permitir_alternativo;
    e->rumbo_objetivo = rumbo + 90.0f * (float)e->sentido;
    e->inicio_us = ahora;
    cambiar(e, EV_FRENO, ahora, 0u);
}

void evasion_reanudar_lateral(evasion_t *e, float rumbo, int sentido,
                              bool alternativo, float recorrido, uint64_t ahora) {
    memset(e, 0, sizeof(*e));
    e->rumbo_base = rumbo;
    e->sentido = (sentido < 0) ? -1 : 1;
    e->alternativo = alternativo;
    e->recorrido = (recorrido > 0.0f) ? recorrido : 0.0f;
    e->rumbo_objetivo = rumbo + 90.0f * (float)e->sentido;
    e->inicio_us = ahora;
    cambiar(e, EV_FRENO, ahora, 0u);
}

void evasion_reanudar_retorno(evasion_t *e, float rumbo, int sentido, uint64_t ahora) {
    memset(e, 0, sizeof(*e));
    e->rumbo_base = rumbo;
    e->sentido = (sentido < 0) ? -1 : 1;
    e->alternativo = true;
    e->recorrido = CARRIL_PASO_MM;
    e->rumbo_objetivo = rumbo + 180.0f * (float)e->sentido;
    e->inicio_us = ahora;
    cambiar(e, EV_FRENO_RETORNO, ahora, 0u);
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
                                 float ds, uint64_t ahora) {
    if (e->fase == EV_INACTIVA || e->fase == EV_FIN || e->fase == EV_ABORTO) {
        return EV_PARAR;
    }
    if (t->estado == TOF_FALLO || t->estado == TOF_SIN_DATOS || !isfinite(ds)
        || (ahora - e->inicio_us >= EVASION_TOTAL_US)) {
        return abortar(e);
    }
    if (cercana(t)) {
        const bool saliendo = e->saliendo_cercana
                              && (e->fase == EV_FRENO || e->fase == EV_GIRO_LATERAL);
        if (!saliendo) {
            if (!e->alternativo && (e->fase == EV_GIRO_LATERAL
                                    || e->fase == EV_VERIFICAR_LATERAL
                                    || e->fase == EV_PASO)) {
                return intentar_opuesto(e, t, true, ahora);
            }
            return abortar(e);
        }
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
                return abortar(e);
            }
            return EV_GIRAR;

        case EV_VERIFICAR_LATERAL:
            if (confirmar(e, t, ahora)) {
                cambiar(e, EV_PASO, ahora, t->muestras);
            } else if (elapsed >= EVASION_VERIFICAR_US
                       || (elapsed >= EVASION_ASENTAR_US && t->valida && t->mm < TOF_UMBRAL_STOP_MM)) {
                return intentar_opuesto(e, t, false, ahora);
            }
            return EV_PARAR;

        case EV_PASO:
            if (elapsed >= EVASION_PASO_MAX_US || (t->valida && t->mm < TOF_UMBRAL_STOP_MM)) {
                return intentar_opuesto(e, t, false, ahora);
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
                return abortar(e);
            }
            return EV_PARAR;

        default:
            return abortar(e);
    }
}

void evasion_giro_terminado(evasion_t *e, const navegacion_tof_t *t, uint64_t ahora) {
    if (e->fase == EV_GIRO_LATERAL) {
        e->saliendo_cercana = false;
        cambiar(e, EV_VERIFICAR_LATERAL, ahora, t->muestras);
    } else if (e->fase == EV_GIRO_RETORNO) {
        cambiar(e, EV_VERIFICAR_RETORNO, ahora, t->muestras);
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
