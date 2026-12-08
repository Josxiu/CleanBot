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
    o->sin_retorno_seguidas = 0u;
    if (!valida) {
        o->libres = 0u;  /* Una invalida interrumpe la confirmacion de espacio libre. */
        limpiar_filtro(o);
        if (o->invalidas_seguidas < TOF_MAX_INVALIDAS) o->invalidas_seguidas++;
        if (o->estado == TOF_SIN_RETORNO || !o->hay_valida || o->invalidas_seguidas >= TOF_MAX_INVALIDAS) {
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
    } else if (o->estado == TOF_SIN_RETORNO) {
        /* Ya habia permiso degradado; recuperar permiso normal solo con distancia suficiente. */
        if (mm >= TOF_UMBRAL_LIBRE_MM) o->estado = TOF_LIBRE;
        else { o->estado = TOF_NO_VALIDO; o->libres = 0u; }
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
    /* Solo los centinelas 8190/8191 con estados opticos candidatos; 6 y 9
       aparecieron en los ensayos. No equivale a RangeStatus de la API ST. */
    return TOF_PERMITIR_SIN_RETORNO && (mm == 8190u || mm == 8191u) &&
           (bruto == 4u || bruto == 6u || bruto == 9u);
}
void obstaculo_actualizar_sin_retorno(obstaculo_t *o, uint64_t ahora) {
    obstaculo_vigilar(o, ahora);
    if (o->estado == TOF_FALLO) return;
    o->ultima_muestra_us = ahora;
    o->libres = 0u;
    limpiar_filtro(o);
    if (o->sin_retorno_seguidas < TOF_CONFIRMAR_SIN_RETORNO) ++o->sin_retorno_seguidas;
    /* No renovar permiso por un unico centinela. Tres muestras consecutivas
       permiten marcha reducida, incluso al iniciar en espacio abierto. */
    if (o->sin_retorno_seguidas >= TOF_CONFIRMAR_SIN_RETORNO) {
        o->estado = TOF_SIN_RETORNO;
        o->ultima_valida_us = ahora; /* vigencia del permiso optico degradado */
        o->hay_valida = true;
        o->invalidas_seguidas = 0u;
    }
}
bool obstaculo_puede_avanzar(const obstaculo_t *o, uint64_t ahora) {
    return (o->estado == TOF_LIBRE || o->estado == TOF_SIN_RETORNO) && o->hay_valida &&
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
        case TOF_SIN_RETORNO: return "SIN_RETORNO";
        default: return "DESCONOCIDO";
    }
}
