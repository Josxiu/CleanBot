/** @file obstaculo.c
 * @brief Logica independiente del SDK: decision de obstaculo, mediana de 3, histeresis y vigencia.
 */
#include "obstaculo.h"
#include <string.h>

static void limpiar_filtro(obstaculo_t *o) {
    o->n_hist = 0u;
    o->indice = 0u;
    o->filtrada_mm = 0u;
}

static uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) {
        const uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        const uint16_t t = b;
        b = c;
        c = t;
    }
    return (a > b) ? a : b;
}

void obstaculo_iniciar(obstaculo_t *o, uint64_t ahora) {
    memset(o, 0, sizeof(*o));
    o->estado = TOF_SIN_DATOS;
    o->ultima_muestra_us = ahora;
}

void obstaculo_fallo(obstaculo_t *o) {
    o->estado = TOF_FALLO;
    o->libres = 0u;
    o->hay_valida = false;
    limpiar_filtro(o);
}

void obstaculo_vigilar(obstaculo_t *o, uint64_t ahora) {
    if (o->estado == TOF_FALLO) {
        return;
    }
    if (ahora - o->ultima_muestra_us >= TOF_MAX_SIN_MUESTRA_US) {
        obstaculo_fallo(o);
    } else if (o->hay_valida && ahora - o->ultima_valida_us >= TOF_MAX_SIN_VALIDO_US) {
        o->estado = TOF_NO_VALIDO;
        o->hay_valida = false;
        o->libres = 0u;
        limpiar_filtro(o);
    }
}

void obstaculo_actualizar(obstaculo_t *o, bool valida, uint16_t mm, uint64_t ahora) {
    obstaculo_vigilar(o, ahora);
    if (o->estado == TOF_FALLO) {
        return;
    }
    o->ultima_muestra_us = ahora;
    o->sin_retorno_seguidas = 0u;

    if (!valida) {
        o->libres = 0u;
        limpiar_filtro(o);
        if (o->invalidas_seguidas < TOF_MAX_INVALIDAS) {
            o->invalidas_seguidas++;
        }
        if (o->estado == TOF_SIN_RETORNO || !o->hay_valida
            || o->invalidas_seguidas >= TOF_MAX_INVALIDAS) {
            o->estado = TOF_NO_VALIDO;
            o->hay_valida = false;
        }
        return;
    }

    o->invalidas_seguidas = 0u;
    o->ultima_valida_us = ahora;
    o->hay_valida = true;
    o->historial[o->indice] = mm;
    o->indice = (o->indice + 1u) % 3u;
    if (o->n_hist < 3u) {
        o->n_hist++;
    }
    o->filtrada_mm = (o->n_hist == 3u)
                   ? mediana3(o->historial[0], o->historial[1], o->historial[2])
                   : mm;

    /* La parada usa la lectura directa, sin retraso de la mediana. */
    if (mm < TOF_UMBRAL_STOP_MM) {
        o->estado = TOF_OBSTACULO;
        o->libres = 0u;
    } else if (o->estado == TOF_SIN_RETORNO) {
        if (mm >= TOF_UMBRAL_LIBRE_MM) {
            o->estado = TOF_LIBRE;
        } else {
            o->estado = TOF_NO_VALIDO;
            o->libres = 0u;
        }
    } else if (o->estado != TOF_LIBRE) {
        if (mm >= TOF_UMBRAL_LIBRE_MM) {
            if (++o->libres >= TOF_MUESTRAS_LIBRE) {
                o->estado = TOF_LIBRE;
                o->libres = 0u;
            }
        } else {
            o->libres = 0u;
        }
    }
}

bool obstaculo_codigo_sin_retorno(uint8_t bruto, uint16_t mm) {
    return TOF_PERMITIR_SIN_RETORNO
        && (mm == 8190u || mm == 8191u)
        && (bruto == 4u || bruto == 6u);       /* el 9 lo daba el parachoques dentro del cono */
}

void obstaculo_actualizar_sin_retorno(obstaculo_t *o, uint64_t ahora) {
    obstaculo_vigilar(o, ahora);
    if (o->estado == TOF_FALLO) {
        return;
    }
    o->ultima_muestra_us = ahora;
    o->invalidas_seguidas = 0u;
    o->libres = 0u;
    limpiar_filtro(o);
    if (o->sin_retorno_seguidas < TOF_CONFIRMAR_SIN_RETORNO) {
        o->sin_retorno_seguidas++;
    }
    if (o->sin_retorno_seguidas >= TOF_CONFIRMAR_SIN_RETORNO) {
        o->estado = TOF_SIN_RETORNO;
        o->ultima_valida_us = ahora;
        o->hay_valida = true;
    }
}

bool obstaculo_puede_avanzar(const obstaculo_t *o, uint64_t ahora) {
    return (o->estado == TOF_LIBRE || o->estado == TOF_SIN_RETORNO)
        && o->hay_valida
        && (ahora - o->ultima_valida_us < TOF_MAX_SIN_VALIDO_US)
        && (ahora - o->ultima_muestra_us < TOF_MAX_SIN_MUESTRA_US);
}

const char *obstaculo_nombre(tof_estado_t estado) {
    switch (estado) {
        case TOF_SIN_DATOS:   return "SIN_DATOS";
        case TOF_LIBRE:       return "LIBRE";
        case TOF_OBSTACULO:   return "OBSTACULO";
        case TOF_NO_VALIDO:   return "NO_VALIDO";
        case TOF_FALLO:       return "FALLO";
        case TOF_SIN_RETORNO: return "SIN_RETORNO";
        default:              return "DESCONOCIDO";
    }
}
