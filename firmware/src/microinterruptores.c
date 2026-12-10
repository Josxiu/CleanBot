/** @file microinterruptores.c
 * @brief Microinterruptores (parachoques y, mas adelante, boton START/STOP) leidos por polling.
 */
#include "microinterruptores.h"

#include "hardware/gpio.h"

static bool leer_pulsado(const boton_t *b) {
    return gpio_get(b->pin) == b->nivel_activo;
}

void boton_iniciar(boton_t *b, unsigned pin, bool nivel_activo, uint8_t umbral_ticks) {
    b->pin = pin;
    b->nivel_activo = nivel_activo;
    b->umbral = (umbral_ticks > 0u) ? umbral_ticks : 1u;
    b->cuenta = 0u;
    b->bandera = false;

    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
    b->presionado = leer_pulsado(b);
}

/** Filtro por conteo: el cambio se acepta tras umbral muestras seguidas iguales. */
void boton_atender(boton_t *b) {
    const bool pulsado = leer_pulsado(b);
    if (pulsado == b->presionado) {
        b->cuenta = 0u;
        return;
    }
    if (++b->cuenta >= b->umbral) {
        b->presionado = pulsado;
        b->cuenta = 0u;
        if (pulsado) {
            b->bandera = true;      /* flanco de pulsacion confirmado */
        }
    }
}

bool boton_fue_presionado(boton_t *b) {
    const bool hubo = b->bandera;
    b->bandera = false;
    return hubo;
}

bool boton_esta_presionado(const boton_t *b) {
    return b->presionado;
}
