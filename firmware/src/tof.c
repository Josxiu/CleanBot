/** @file tof.c
 * @brief Servicio ToF VL53L0X: une distancia (I2C0 por IRQ), obstaculo y GP8 (GPIO1).
 */
#include "tof.h"

#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"

#define CONSULTA_NIVEL_US   5000u

/** Bandera levantada por isr_tof_gpio (flanco de bajada en GP8). */
volatile bool flag_tof_dato = false;

static distancia_t sensor;
static obstaculo_t detector;
static muestra_t muestra;
static tof_config_t cfg;
static tof_info_t info;
static uint64_t ultima_consulta_us = 0u;
static bool iniciado = false;
static bool intento = false;

/** ISR raw para GP8 (compatible con las ISR de encoders en IO_IRQ_BANK0). */
static void isr_tof_gpio(void) {
    const uint32_t eventos = gpio_get_irq_event_mask(cfg.irq);
    if ((eventos & GPIO_IRQ_EDGE_FALL) != 0u) {
        gpio_acknowledge_irq(cfg.irq, GPIO_IRQ_EDGE_FALL);
        flag_tof_dato = true;
    }
}

static void registrar_fallo(const char *motivo) {
    obstaculo_fallo(&detector);
    info.motivo = motivo;
    info.valida = false;
    if (iniciado) {
        gpio_set_irq_enabled(cfg.irq, GPIO_IRQ_EDGE_FALL, false);
        distancia_deshabilitar_irq(&sensor);
    }
}

static void procesar_muestra(void) {
    const uint64_t ahora = time_us_64();
    info.intervalo_us = info.muestras ? (uint32_t)(ahora - detector.ultima_muestra_us) : 0u;
    info.muestras++;
    if (!muestra.candidata) {
        info.invalidas++;
    }
    info.raw_mm = muestra.mm;
    info.estado_bruto = muestra.estado_bruto;
    info.lectura_us = muestra.espera_us;
    info.valida = muestra.candidata;

    const bool sin_retorno = obstaculo_codigo_sin_retorno(muestra.estado_bruto, muestra.mm);
    if (sin_retorno) {
        obstaculo_actualizar_sin_retorno(&detector, ahora);
    } else {
        obstaculo_actualizar(&detector, muestra.candidata, muestra.mm, ahora);
    }

    if (detector.estado == TOF_FALLO) {
        registrar_fallo("sin_muestras_150ms");
    } else if (sin_retorno) {
        info.motivo = (detector.estado == TOF_SIN_RETORNO)
                    ? "sin_retorno_marcha_reducida" : "confirmando_sin_retorno";
    } else if (!muestra.candidata && (muestra.mm == 8190u || muestra.mm == 8191u)) {
        info.motivo = "codigo_819x_no_valido";
    } else if (detector.estado == TOF_NO_VALIDO) {
        info.motivo = "sin_distancia_valida";
    } else if (!muestra.candidata) {
        info.motivo = "invalida_transitoria";
    } else {
        info.motivo = "ok";
    }
}

bool tof_iniciar(const tof_config_t *config) {
    if (intento) {
        return iniciado && detector.estado != TOF_FALLO;
    }
    intento = true;
    memset(&info, 0, sizeof(info));
    obstaculo_iniciar(&detector, time_us_64());
    info.motivo = "inicio";

    if (!config || !config->bus || config->irq >= 30u || config->sda >= 30u
        || config->scl >= 30u || config->irq == config->sda
        || config->irq == config->scl || config->sda == config->scl
        || config->frecuencia_hz == 0u) {
        registrar_fallo("configuracion");
        return false;
    }

    cfg = *config;
    sensor.bus = cfg.bus;
    info.frecuencia_hz = i2c_init(cfg.bus, cfg.frecuencia_hz);
    gpio_set_function(cfg.sda, GPIO_FUNC_I2C);
    gpio_set_function(cfg.scl, GPIO_FUNC_I2C);
    gpio_pull_up(cfg.sda);
    gpio_pull_up(cfg.scl);

    gpio_init(cfg.irq);
    gpio_set_dir(cfg.irq, GPIO_IN);
    gpio_disable_pulls(cfg.irq);    /* pull-up del carrier */
    sleep_ms(100);

    if (!distancia_iniciar(&sensor)) {
        registrar_fallo(sensor.etapa);
        return false;
    }

    flag_tof_dato = false;
    ultima_consulta_us = time_us_64();

    /* No altera la prioridad de IO_IRQ_BANK0 (compartida con encoders). */
    gpio_add_raw_irq_handler_masked(1u << cfg.irq, isr_tof_gpio);
    gpio_acknowledge_irq(cfg.irq, GPIO_IRQ_EDGE_FALL);
    gpio_set_irq_enabled(cfg.irq, GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);

    iniciado = true;
    obstaculo_iniciar(&detector, time_us_64());
    info.motivo = "esperando_datos";
    return true;
}

void tof_vigilar(void) {
    if (!iniciado || detector.estado == TOF_FALLO) {
        return;
    }
    const uint64_t ahora = time_us_64();
    obstaculo_vigilar(&detector, ahora);
    if (detector.estado == TOF_FALLO) {
        registrar_fallo("sin_muestras_150ms");
        return;
    }
    if (detector.estado == TOF_NO_VALIDO) {
        info.motivo = "sin_distancia_valida";
    }
    /* Respaldo por nivel si GP8 quedo en bajo con I2C0 libre (sin bloquear). */
    if (!distancia_ocupado() && !gpio_get(cfg.irq)
        && (ahora - ultima_consulta_us >= CONSULTA_NIVEL_US)) {
        ultima_consulta_us = ahora;
        info.por_nivel++;
        (void)distancia_pedir_lectura(&sensor);
    }
}

void tof_atender(void) {
    if (!iniciado || detector.estado == TOF_FALLO) {
        flag_tof_dato = false;
        flag_tof_i2c = false;
        return;
    }

    if (flag_tof_i2c) {
        const distancia_evento_t ev = distancia_atender_i2c(&sensor, &muestra);
        if (ev == DIST_EVENTO_ERROR) {
            registrar_fallo(sensor.etapa);
            return;
        }
        if (ev == DIST_EVENTO_MUESTRA) {
            procesar_muestra();
        }
    }

    if (flag_tof_dato && !distancia_ocupado()) {
        flag_tof_dato = false;
        info.irq++;
        ultima_consulta_us = time_us_64();
        (void)distancia_pedir_lectura(&sensor);
    }
}

bool tof_puede_avanzar(void) {
    return iniciado && obstaculo_puede_avanzar(&detector, time_us_64());
}

void tof_obtener_estado(tof_info_t *out) {
    if (!out) {
        return;
    }
    *out = info;
    out->estado = detector.estado;
    out->filtro_mm = detector.filtrada_mm;
    out->invalidas_seguidas = detector.invalidas_seguidas;
    out->puede_avanzar = tof_puede_avanzar();
    const uint64_t edad = detector.hay_valida
                        ? (time_us_64() - detector.ultima_valida_us) / 1000u
                        : UINT32_MAX;
    out->edad_valida_ms = (edad > UINT32_MAX) ? UINT32_MAX : (uint32_t)edad;
}
