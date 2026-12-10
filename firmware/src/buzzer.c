/** @file buzzer.c
 * @brief Subsistema de buzzer (RNF-03): patrones de pitidos segun el modo y las alertas, sin bloquear.
 */
#include "buzzer.h"
#include "config.h"

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"

#if BUZZER_PASIVO && ((GP_BUZZER >> 1) & 7u) == ((GP_SUCCION >> 1) & 7u)
#error "El buzzer pasivo comparte bloque PWM con el ventilador: usar otro pin (p. ej. GP20)"
#endif

#define PWM_TOPE    999u        /**< buzzer pasivo: 1000 pasos de ciclo util */

typedef struct {
    uint16_t encendido_ms;
    uint16_t apagado_ms;
    uint8_t  veces;         /* pitidos por rafaga */
    uint16_t pausa_ms;      /* silencio entre rafagas; 0 = suena una sola vez */
} patron_t;

static const patron_t PATRON_ARRANQUE  = { 120u,   0u, 1u,     0u };   /**< empieza a limpiar */
static const patron_t PATRON_ESCAPE    = { 300u,   0u, 1u,     0u };   /**< rebote encerrado: escapa */
static const patron_t PATRON_SENSOR    = { 100u, 100u, 2u,     0u };   /**< fallo el ToF (sigue sin el) o la IMU */
static const patron_t PATRON_TERMINADO = { 150u, 100u, 3u,     0u };   /**< recorrido terminado: 3 pitidos cortos */
static const patron_t PATRON_SEGURIDAD = { 200u, 200u, 5u,  2000u };   /**< vuelco, atasco, encerrado... */
static const patron_t PATRON_DEPOSITO  = { 600u, 300u, 3u, 10000u };   /**< deposito lleno */

static const patron_t *patron = NULL;   /**< NULL = en silencio */
static uint8_t  pitidos = 0u;           /**< pitidos dados en la rafaga actual */
static bool     sonando = false;
static uint32_t restante_ms = 0u;       /**< tiempo que le queda al tramo actual */
static modo_t   modo_previo = MODO_CALIBRANDO;
static alerta_t alerta_previa = ALERTA_NINGUNA;
static uint32_t escapes_previos = 0u;

static void sonar(bool prender) {
    sonando = prender;
#if BUZZER_PASIVO
    pwm_set_gpio_level(GP_BUZZER, prender ? (PWM_TOPE + 1u) / 2u : 0u);   /* onda cuadrada al 50 % */
#else
    gpio_put(GP_BUZZER, prender);
#endif
}

static void empezar(const patron_t *p) {
    patron = p;
    pitidos = 0u;
    sonar(true);
    restante_ms = p->encendido_ms;
}

static void callar(void) {
    patron = NULL;
    sonar(false);
}

void buzzer_iniciar(void) {
#if BUZZER_PASIVO
    gpio_set_function(GP_BUZZER, GPIO_FUNC_PWM);
    const uint tajada = pwm_gpio_to_slice_num(GP_BUZZER);
    pwm_set_clkdiv(tajada, (float)clock_get_hz(clk_sys) / (float)(BUZZER_HZ * (PWM_TOPE + 1u)));
    pwm_set_wrap(tajada, PWM_TOPE);
    pwm_set_gpio_level(GP_BUZZER, 0u);
    pwm_set_enabled(tajada, true);
#else
    gpio_init(GP_BUZZER);
    gpio_set_dir(GP_BUZZER, GPIO_OUT);
    gpio_put(GP_BUZZER, 0);
#endif
    gpio_pull_down(GP_BUZZER);      /* transistor apagado mientras el pin no maneja */
}

/** Elige el patron cuando cambian el modo, la alerta o el numero de escapes. */
static void detectar_eventos(modo_t modo, alerta_t alerta, uint32_t escapes) {
    if (modo != modo_previo) {
        if (modo == MODO_SEGURIDAD) {
            empezar(&PATRON_SEGURIDAD);
        } else if (modo == MODO_DEPOSITO_LLENO) {
            empezar(&PATRON_DEPOSITO);
        } else if (navegacion_andando(modo) && !navegacion_andando(modo_previo)) {
            empezar(&PATRON_ARRANQUE);
        } else if (patron != NULL && patron->pausa_ms != 0u) {
            callar();                   /* salio de seguridad o deposito: deja de sonar */
        }
    } else if (escapes != escapes_previos) {
        empezar(&PATRON_ESCAPE);
    }
    /* aparte del cambio de modo: estas alertas pueden llegar al pasar a reposo */
    if (alerta != alerta_previa && modo != MODO_SEGURIDAD) {
        if (alerta == ALERTA_TOF || alerta == ALERTA_IMU) {
            empezar(&PATRON_SENSOR);
        } else if (alerta == ALERTA_RECORRIDO_TERMINADO) {
            empezar(&PATRON_TERMINADO);
        }
    }
    escapes_previos = escapes;
    modo_previo = modo;
    alerta_previa = alerta;
}

void buzzer_atender(const navegacion_estado_t *est) {
    detectar_eventos(est->modo, est->alerta, est->escapes);
    if (patron == NULL) {
        return;
    }
    if (restante_ms > CONTROL_PERIODO_MS) {
        restante_ms -= CONTROL_PERIODO_MS;
        return;
    }
    if (sonando) {
        sonar(false);
        pitidos++;
        if (pitidos < patron->veces) {
            restante_ms = patron->apagado_ms;
        } else if (patron->pausa_ms != 0u) {
            pitidos = 0u;
            restante_ms = patron->pausa_ms;     /* silencio entre rafagas */
        } else {
            patron = NULL;                      /* patron de una sola vez: termino */
        }
    } else {
        sonar(true);
        restante_ms = patron->encendido_ms;
    }
}
