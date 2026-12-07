/* Logica independiente del SDK: decision, histeresis y vigencia de datos. */
#include "obstaculo.h"
#include <string.h>

void obstaculo_iniciar(obstaculo_t *o, uint64_t ahora) {
    memset(o, 0, sizeof(*o));
    o->estado = TOF_SIN_DATOS;
    o->ultima_muestra_us = ahora;
}

static void limpiar_filtro(obstaculo_t *o) {
    o->n_hist = o->indice = 0u;
    o->filtrada_mm = 0u;
}

void obstaculo_fallo(obstaculo_t *o) {
    o->estado = TOF_FALLO;  /* Enclavado hasta reiniciar el modulo. */
    o->libres = 0u;
    o->hay_valida = false;
    limpiar_filtro(o);
}

void obstaculo_vigilar(obstaculo_t *o, uint64_t ahora) {
    if (o->estado == TOF_FALLO) return;
    if (ahora - o->ultima_muestra_us >= TOF_MAX_SIN_MUESTRA_US) {
        obstaculo_fallo(o);
    } else if (o->hay_valida && ahora - o->ultima_valida_us >= TOF_MAX_SIN_VALIDO_US) {
        o->estado = TOF_NO_VALIDO;
        o->hay_valida = false;
        o->libres = 0u;
        limpiar_filtro(o);
    }
}

static uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t=a; a=b; b=t; }
    if (b > c) { uint16_t t=b; b=c; c=t; }
    return a > b ? a : b;
}

void obstaculo_actualizar(obstaculo_t *o, bool valida, uint16_t mm, uint64_t ahora) {
    obstaculo_vigilar(o, ahora);  /* Un dato tardio no borra un fallo. */
    if (o->estado == TOF_FALLO) return;
    o->ultima_muestra_us = ahora;
    if (!valida) {
        o->libres = 0u;  /* Una invalida interrumpe la confirmacion de espacio libre. */
        limpiar_filtro(o);
        if (o->invalidas_seguidas < TOF_MAX_INVALIDAS) o->invalidas_seguidas++;
        if (!o->hay_valida || o->invalidas_seguidas >= TOF_MAX_INVALIDAS) {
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
    if (o->n_hist < 3u) o->n_hist++;
    o->filtrada_mm = o->n_hist == 3u ?
        mediana3(o->historial[0],o->historial[1],o->historial[2]) : mm;

    /* La parada usa el dato directo, no la mediana. */
    if (mm < TOF_UMBRAL_STOP_MM) {
        o->estado = TOF_OBSTACULO;
        o->libres = 0u;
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

bool obstaculo_puede_avanzar(const obstaculo_t *o, uint64_t ahora) {
    return o->estado == TOF_LIBRE && o->hay_valida &&
           ahora - o->ultima_valida_us < TOF_MAX_SIN_VALIDO_US &&
           ahora - o->ultima_muestra_us < TOF_MAX_SIN_MUESTRA_US;
}

const char *obstaculo_nombre(tof_estado_t estado) {
    switch (estado) {
        case TOF_SIN_DATOS: return "SIN_DATOS";
        case TOF_LIBRE: return "LIBRE";
        case TOF_OBSTACULO: return "OBSTACULO";
        case TOF_NO_VALIDO: return "NO_VALIDO";
        case TOF_FALLO: return "FALLO";
        default: return "DESCONOCIDO";
    }
}
