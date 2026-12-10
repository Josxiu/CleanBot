/** @file traccion.c
 * @brief Subsistema de traccion: TB6612FNG, encoders por IRQ, control PI y atasco.
 */
#include "traccion.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

/** Paso de cuadratura segun (estado_ant << 2) | estado_nuevo. */
static const int8_t TABLA_ENC[16] = {
    0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0
};

typedef struct {
    unsigned pin_pwm, pin_in1, pin_in2;
    unsigned pin_c1, pin_c2;
    int      sentido;
    unsigned slice, canal;
    uint16_t tope;
    uint8_t  estado_enc;
    int32_t  pulsos_ant;
    float    integral;
    float    pwm;
    uint32_t ticks_atasco;
    uint32_t ticks_signo;
} motor_t;

static motor_t motor_a, motor_b;

/** Unicos datos tocados por las ISR de encoders. */
static volatile int32_t pulsos_a = 0;
static volatile int32_t pulsos_b = 0;

static traccion_estado_t est;
static uint32_t t_anterior_us = 0u;

static inline uint8_t leer_canales(unsigned c1, unsigned c2) {
    return (uint8_t)((gpio_get(c1) << 1) | gpio_get(c2));
}

static inline void atender_enc(motor_t *m, volatile int32_t *pulsos) {
    const uint32_t ev1 = gpio_get_irq_event_mask(m->pin_c1);
    const uint32_t ev2 = gpio_get_irq_event_mask(m->pin_c2);
    if (ev1) {
        gpio_acknowledge_irq(m->pin_c1, ev1);
    }
    if (ev2) {
        gpio_acknowledge_irq(m->pin_c2, ev2);
    }
    const uint8_t nuevo = leer_canales(m->pin_c1, m->pin_c2);
    *pulsos += TABLA_ENC[(m->estado_enc << 2) | nuevo];
    m->estado_enc = nuevo;
}

/** ISR encoder A (GP6/GP7): limpia flancos y actualiza pulsos_a. */
static void isr_encoder_a(void) {
    atender_enc(&motor_a, &pulsos_a);
}

/** ISR encoder B (GP2/GP3): limpia flancos y actualiza pulsos_b. */
static void isr_encoder_b(void) {
    atender_enc(&motor_b, &pulsos_b);
}

static float limitar(float x, float min_v, float max_v) {
    if (x < min_v) {
        return min_v;
    }
    if (x > max_v) {
        return max_v;
    }
    return x;
}

static void iniciar_pwm(motor_t *m) {
    const uint32_t clk = clock_get_hz(clk_sys);
    uint32_t div = (clk / MOTOR_PWM_HZ + 65535u) / 65536u;
    if (div < 1u) {
        div = 1u;
    }
    m->tope = (uint16_t)(clk / (div * MOTOR_PWM_HZ) - 1u);

    gpio_set_function(m->pin_pwm, GPIO_FUNC_PWM);
    m->slice = pwm_gpio_to_slice_num(m->pin_pwm);
    m->canal = pwm_gpio_to_channel(m->pin_pwm);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&cfg, div);
    pwm_config_set_wrap(&cfg, m->tope);
    pwm_init(m->slice, &cfg, false);
    pwm_set_chan_level(m->slice, m->canal, 0u);
    pwm_set_enabled(m->slice, true);
}

static void configurar_motor(motor_t *m, unsigned pwm, unsigned in1, unsigned in2,
                             unsigned c1, unsigned c2, int sentido,
                             irq_handler_t isr) {
    memset(m, 0, sizeof(*m));
    m->pin_pwm = pwm;
    m->pin_in1 = in1;
    m->pin_in2 = in2;
    m->pin_c1 = c1;
    m->pin_c2 = c2;
    m->sentido = sentido;

    gpio_init(in1);
    gpio_set_dir(in1, GPIO_OUT);
    gpio_put(in1, 0);
    gpio_init(in2);
    gpio_set_dir(in2, GPIO_OUT);
    gpio_put(in2, 0);
    iniciar_pwm(m);

    gpio_init(c1);
    gpio_set_dir(c1, GPIO_IN);
    gpio_pull_up(c1);
    gpio_init(c2);
    gpio_set_dir(c2, GPIO_IN);
    gpio_pull_up(c2);
    m->estado_enc = leer_canales(c1, c2);

    gpio_add_raw_irq_handler_masked((1u << c1) | (1u << c2), isr);
    const uint32_t flancos = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;
    gpio_set_irq_enabled(c1, flancos, true);
    gpio_set_irq_enabled(c2, flancos, true);
}

static void aplicar_pwm(motor_t *m, float porcentaje) {
    porcentaje = limitar(porcentaje, -100.0f, 100.0f);
    m->pwm = porcentaje;
    const float motor = porcentaje * (float)m->sentido;
    gpio_put(m->pin_in1, motor > 0.0f ? 1 : 0);
    gpio_put(m->pin_in2, motor < 0.0f ? 1 : 0);
    const float mag = fabsf(motor);
    pwm_set_chan_level(m->slice, m->canal, (uint16_t)(mag / 100.0f * (float)(m->tope + 1u)));
}

static void frenar_motor(motor_t *m) {
    gpio_put(m->pin_in1, 1);
    gpio_put(m->pin_in2, 1);
    pwm_set_chan_level(m->slice, m->canal, 0u);
    m->pwm = 0.0f;
    m->integral = 0.0f;
    m->ticks_atasco = 0u;
    m->ticks_signo = 0u;
}

static float paso_pi(motor_t *m, float meta_rpm, float medida_rpm, float dt) {
    if (meta_rpm == 0.0f) {
        frenar_motor(m);
        return 0.0f;
    }
    const float error = meta_rpm - medida_rpm;
    m->integral = limitar(m->integral + error * dt, -PI_INTEGRAL_MAX, PI_INTEGRAL_MAX);
    float salida = PI_KFF * meta_rpm + PI_KP * error + PI_KI * m->integral;

    /* Antisaturacion: con la salida en el tope, el integral no sigue creciendo. */
    if (fabsf(salida) > 100.0f && error * meta_rpm > 0.0f) {
        const float tope = (meta_rpm > 0.0f) ? 100.0f : -100.0f;
        m->integral = limitar((tope - PI_KFF * meta_rpm - PI_KP * error) / PI_KI,
                              -PI_INTEGRAL_MAX, PI_INTEGRAL_MAX);
    }
    /* Sin par contrario: si la rueda va muy rapido solo se suelta, no se invierte el motor. */
    salida = (meta_rpm > 0.0f) ? limitar(salida, 0.0f, 100.0f) : limitar(salida, -100.0f, 0.0f);
    aplicar_pwm(m, salida);
    return m->pwm;
}

/** Encoder o motor invertido: la rueda gira firme al lado contrario de la meta durante 0,3 s. */
static bool signo_contrario(motor_t *m, float meta_rpm, float medida_rpm) {
    const bool contrario = (fabsf(meta_rpm) >= ATASCO_META_MIN)
                        && (fabsf(medida_rpm) >= ENCODER_SIGNO_MIN_RPM)
                        && (meta_rpm * medida_rpm < 0.0f);
    m->ticks_signo = contrario ? m->ticks_signo + 1u : 0u;
    return m->ticks_signo >= ENCODER_SIGNO_TICKS;
}

/** Atasco: meta >= ATASCO_META_MIN, PWM >= 70 % y rueda a menos de 5 RPM durante 0,3 s. */
static bool verificar_atasco(motor_t *m, float meta_rpm, float medida_rpm) {
    const float meta_abs = fabsf(meta_rpm);
    const float rpm_abs = fabsf(medida_rpm);
    const float pwm_abs = fabsf(m->pwm);

    const bool sospecha = (meta_abs >= ATASCO_META_MIN)
                       && (pwm_abs >= ATASCO_PWM_MIN)
                       && (rpm_abs < ATASCO_RPM_MIN);
    if (sospecha) {
        if (m->ticks_atasco < ATASCO_TICKS) {
            m->ticks_atasco++;
        }
    } else {
        m->ticks_atasco = 0u;
    }
    return m->ticks_atasco >= ATASCO_TICKS;
}

void traccion_iniciar(void) {
    gpio_init(PIN_STBY);
    gpio_set_dir(PIN_STBY, GPIO_OUT);
    gpio_put(PIN_STBY, 0);

    pulsos_a = 0;
    pulsos_b = 0;
    memset(&est, 0, sizeof(est));

    configurar_motor(&motor_a, PIN_A_PWM, PIN_A_IN1, PIN_A_IN2,
                     PIN_A_ENC_C1, PIN_A_ENC_C2, RUEDA_A_SENTIDO, isr_encoder_a);
    configurar_motor(&motor_b, PIN_B_PWM, PIN_B_IN1, PIN_B_IN2,
                     PIN_B_ENC_C1, PIN_B_ENC_C2, RUEDA_B_SENTIDO, isr_encoder_b);

    irq_set_priority(IO_IRQ_BANK0, PRIORIDAD_IRQ_GPIO);
    irq_set_enabled(IO_IRQ_BANK0, true);
    t_anterior_us = time_us_32();
}

void traccion_habilitar(bool activo) {
    gpio_put(PIN_STBY, activo ? 1 : 0);
}

void traccion_fijar_metas(float rpm_a, float rpm_b) {
    if (est.atasco || est.signo_incorrecto) {
        est.meta_a = 0.0f;
        est.meta_b = 0.0f;
        return;
    }
    /* Al cambiar el sentido de la meta, el integral anterior ya no sirve. */
    if (rpm_a * est.meta_a < 0.0f) {
        motor_a.integral = 0.0f;
        motor_a.ticks_signo = 0u;
    }
    if (rpm_b * est.meta_b < 0.0f) {
        motor_b.integral = 0.0f;
        motor_b.ticks_signo = 0u;
    }
    est.meta_a = rpm_a;
    est.meta_b = rpm_b;
}

void traccion_detener(void) {
    est.meta_a = 0.0f;
    est.meta_b = 0.0f;
    frenar_motor(&motor_a);
    frenar_motor(&motor_b);
    est.pwm_a = 0.0f;
    est.pwm_b = 0.0f;
}

void traccion_atender(void) {
    const uint32_t ahora_us = time_us_32();
    float dt = (float)(ahora_us - t_anterior_us) * 1e-6f;
    t_anterior_us = ahora_us;
    if (dt <= 0.0f || dt > CONTROL_DT_MAX_S) {
        dt = (float)CONTROL_PERIODO_MS / 1000.0f;
    }

    /* Copia en seccion critica de los conteos actualizados por las ISR. */
    const uint32_t irq = save_and_disable_interrupts();
    const int32_t pa = pulsos_a;
    const int32_t pb = pulsos_b;
    restore_interrupts(irq);

    const int32_t da = ENCODER_A_SENTIDO * motor_a.sentido * (pa - motor_a.pulsos_ant);
    const int32_t db = ENCODER_B_SENTIDO * motor_b.sentido * (pb - motor_b.pulsos_ant);
    motor_a.pulsos_ant = pa;
    motor_b.pulsos_ant = pb;

    est.dt = dt;
    est.ds_a = (float)da * MM_POR_PULSO;
    est.ds_b = (float)db * MM_POR_PULSO;
    est.rpm_a = (float)da / PULSOS_POR_VUELTA * 60.0f / dt;
    est.rpm_b = (float)db / PULSOS_POR_VUELTA * 60.0f / dt;

    if (est.atasco || est.signo_incorrecto) {
        traccion_detener();
        return;
    }

    if (signo_contrario(&motor_a, est.meta_a, est.rpm_a)
        || signo_contrario(&motor_b, est.meta_b, est.rpm_b)) {
        est.signo_incorrecto = true;
        traccion_detener();
        return;
    }
    est.pwm_a = paso_pi(&motor_a, est.meta_a, est.rpm_a, dt);
    est.pwm_b = paso_pi(&motor_b, est.meta_b, est.rpm_b, dt);

    if (verificar_atasco(&motor_a, est.meta_a, est.rpm_a)
        || verificar_atasco(&motor_b, est.meta_b, est.rpm_b)) {
        est.atasco = true;
        traccion_detener();
    }
}

bool traccion_hay_atasco(void) {
    return est.atasco;
}

bool traccion_signo_incorrecto(void) {
    return est.signo_incorrecto;
}

void traccion_limpiar_atasco(void) {
    est.atasco = false;
    est.signo_incorrecto = false;
    motor_a.ticks_atasco = 0u;
    motor_b.ticks_atasco = 0u;
    motor_a.ticks_signo = 0u;
    motor_b.ticks_signo = 0u;
}

void traccion_obtener_estado(traccion_estado_t *out) {
    *out = est;
}
